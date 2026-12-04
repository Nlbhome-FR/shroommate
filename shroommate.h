// ============================================================
//  ShroommateComponent - routeur + détection + émission KEY
//  G04 (fil KEY du PCB boutons) <-> G18 (fil KEY vers carte LED)
//
//  Architecture finale validée :
//   - Relais G04->G18 temps réel par ISR matériel (indéformable par le WiFi,
//     corrige les faux allumages).
//   - Tâche cœur 0 : émet les commandes HA (cran long) + machine à états.
//   - Détection des appuis physiques réels sur G04 pour remonter l'état.
//
//  Machine à états (logique métier fournie par Nicolas) :
//   - liseuse (8=🔺) / ambiance (7=⭕) : 2 blancs indépendants
//   - RVB (6=🍄) : séquence préprogrammée, juste on/off
//   - température (3=➡️) : chaude->jour->froide->chaude
//   - luminosité (5=⬆️ / 4=⬇️) : 1..10, ±1 cran
//   - Règle température : les 2 blancs éteints -> prochain allumage = chaud ;
//     tant qu'au moins un blanc allumé -> température mémorisée.
//
//  Reconstruction 29/10/2026 - projet stocké dans ~/projets/shroommate (permanent)
// ============================================================
#pragma once
#include "esphome.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"
#include "driver/gpio.h"
#include "driver/rmt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace esphome {
namespace shroommate {

static const char *TAG = "shroommate";

// ----- Capture ISR des fronts de G18 (SEULE source de vérité) -----
// La tâche de détection décode les trames depuis ce buffer : les durées sont
// horodatées par l'interruption matérielle (µs), JAMAIS par une boucle
// logicielle préemptée par le WiFi (qui allongeait les crans -> faux appuis).
// Variables au niveau fichier (adresses globales) : l'ISR reste SANS IRAM_ATTR
// (comme le passthrough) pour éviter les relocations 'l32r'.
static constexpr int CAP_N = 2048;           // événements (fronts) en tampon
                                             // (une émission HA ≈ 900 fronts)
static volatile uint32_t cap_time[CAP_N];    // µs du front
static volatile uint8_t  cap_lvl[CAP_N];    // niveau G18 APRES le front
static volatile uint32_t cap_head = 0;       // prochain index d'écriture (ne se remet pas à 0)

static void isrCaptureStatic(void *arg) {
  (void)arg;
  uint32_t h = cap_head & (CAP_N - 1);
  cap_time[h] = micros();
  cap_lvl[h] = (uint8_t)((GPIO.in >> 18) & 1u);   // G18 réel (même en OUTPUT)
  cap_head++;
}

class ShroommateComponent : public Component {
 public:
  // pins
  static constexpr int PIN_IN = 4;    // G04 : fil KEY venant du PCB boutons
  static constexpr int PIN_OUT = 18;  // G18 : fil KEY vers la carte LED
  static constexpr uint32_t IN_BIT = (1u << PIN_IN);
  static constexpr uint32_t OUT_BIT = (1u << PIN_OUT);

  // timings µs
  static constexpr uint32_t H_US = 296;
  static constexpr uint32_t B_US = 890;
  static constexpr uint32_t L_US = 9718;
  static constexpr uint32_t HL_US = 894;
  static constexpr int NFRAME = 16;
  static constexpr int POST_CMD_MS = 1200;   // latence carte LED
  // seuils détection
  static constexpr uint32_t T_LONG_BAS = 3000;   // bas >= 3 ms = L (début trame)
  static constexpr uint32_t T_LONG_CRAN = 600;   // haut >= 600 µs = cran commande

  // trame de garde : index 0 = L(bas), impair = haut(cran), pair(!=0) = bas
  static constexpr uint16_t FRAME[NFRAME] = {
      L_US, H_US, B_US, H_US, B_US, H_US, B_US, H_US,
      B_US, H_US, B_US, H_US, B_US, H_US, B_US, H_US};

  // ---------- État de la lampe (machine à états) ----------
  bool liseuse_ = false;
  bool ambiance_ = false;
  bool rgb_ = false;
  int  temp_ = 0;      // 0=chaude, 1=jour, 2=froide
  int  lum_ = 10;      // 1..10, initialisé au max

  // callbacks vers les entités HA (template sensors du YAML)
  std::function<void(bool)> cb_liseuse;
  std::function<void(bool)> cb_ambiance;
  std::function<void(bool)> cb_rgb;
  std::function<void(int)>  cb_temp;
  std::function<void(int)>  cb_lum;
  std::function<void(const std::string &)> cb_etat;

  // canal RMT TX pour l'émission des commandes (séparé des canaux 0/1)
  static constexpr rmt_channel_t RMT_CH = RMT_CHANNEL_3;
  rmt_item32_t cmd_items_[144];
  int cmd_len_ = 0;

  ShroommateComponent() = default;

  // ---------- singleton pour accès depuis les lambdas HA ----------
  static ShroommateComponent *get_instance() { return instance_; }
  static void set_instance(ShroommateComponent *c) { instance_ = c; }

  void setup() override {
    instance_ = this;
    // émission continue sans yield -> couper le WDT de la task loop ESPHome
    disableLoopWDT();
    pinMode(PIN_IN, INPUT_PULLDOWN);
    pinMode(PIN_OUT, OUTPUT);
    digitalWrite(PIN_OUT, LOW);

    // relais temps réel G04 -> G18 par ISR matériel (indéformable)
    attachInterruptArg(PIN_IN, &ShroommateComponent::isrPassthroughStatic,
                       (void *)0x3FF44000, CHANGE);

    // capture ISR des fronts de G18 (source de vérité pour la détection)
    attachInterruptArg(PIN_OUT, &isrCaptureStatic, nullptr, CHANGE);
    cap_head = 0;

    // (le driver RMT TX est installé/désinstallé à chaque émission : voir
    //  emit_command — ordre canonique rmt_config puis rmt_driver_install)

    // tâche des commandes HA (cœur 0)
    xTaskCreatePinnedToCore(&ShroommateComponent::routerTaskStatic,
                            "shroommate_router", 8192, this, 1, &(this->router_),
                            0);
    // détection des appuis physiques réels (cœur 1)
    xTaskCreatePinnedToCore(&ShroommateComponent::detectTaskStatic,
                            "shroommate_detect", 8192, this, 1, &(this->detect_),
                            1);

    report_state();
  }

  float get_setup_priority() const override { return setup_priority::LATE; }

  // ----- API appelée par HA (template buttons) -----
  // Emet la commande "cran long" à la position pos (3..8).
  // NE modifie PAS l'état internal : la seule source de vérité est G18.
  // Le détecteur (qui lit G18) verra cette commande et appliquera la machine
  // à états exactement comme un appui physique -> un seul chemin, zéro double.
  void press(int pos) {
    if (pos < 3 || pos > 8) return;   // seuls les crans 3..8 sont des boutons
    ESP_LOGD(TAG, "press() pos=%d", pos);
    pending_ = pos;                    // émet physiquement la commande
  }

  // ----- callback vers HA (détection d'appui réel) -----
  std::function<void(int)> note_press;

 protected:
  static ShroommateComponent *instance_;   // singleton
  TaskHandle_t router_{nullptr}, detect_{nullptr};
  volatile int pending_ = 0;   // commande à émettre (0 = rien)

  static inline bool read_in() {
    return (GPIO.in & (1u << PIN_IN)) != 0;
  }
  // L'état réel de la lampe se lit sur G18 (le fil qui part vers la carte LED) :
  // c'est ce signal que la lampe reçoit et exécute. G04 est une entrée passive
  // sujette aux parasites de couplage -> ne JAMAIS l'utiliser pour la détection.
  static inline bool read_out() {
    return (GPIO.in & (1u << PIN_OUT)) != 0;
  }

  // ----- ISR : relais temps réel G04 -> G18 -----
  // SANS IRAM_ATTR : la fonction reste en flash (ISR Arduino simple OK pour du
  // relais GPIO ; IRAM_ATTR générait une relocation 'l32r literal placed after
  // use' inextricable). Base GPIO en `arg`, accès par offsets immédiats.
  //   in=0x3C, out_w1ts=0x08, out_w1tc=0x0C (base = 0x3FF44000)
  static void isrPassthroughStatic(void *arg) {
    uint32_t base = (uint32_t)arg;
    uint32_t in = *(volatile uint32_t *)(base + 0x3C);
    if (in & (1u << 4))                       // G04
      *(volatile uint32_t *)(base + 0x08) = (1u << 18);   // G18 -> W1TS
    else
      *(volatile uint32_t *)(base + 0x0C) = (1u << 18);   // G18 -> W1TC
  }

  // ----- Machine à états (appliquée à chaque appui phys. ou HA) -----
  void apply_state(int pos) {
    switch (pos) {
      case 8:  // 🔺 triangle : liseuse on/off
        if (rgb_) {
          rgb_ = false;              // éteint le RVB sans toucher aux blancs
        } else {
          // 1er blanc allumé (les 2 étaient éteints) -> température chaud ;
          // sinon (déjà un blanc allumé) on garde la température mémorisée.
          bool avant_aucun = (!liseuse_ && !ambiance_);
          liseuse_ = !liseuse_;
          if (avant_aucun && (liseuse_ || ambiance_)) temp_ = 0;
        }
        break;
      case 7:  // ⭕ rond : ambiance on/off
        if (rgb_) {
          rgb_ = false;
        } else {
          bool avant_aucun = (!liseuse_ && !ambiance_);
          ambiance_ = !ambiance_;
          if (avant_aucun && (liseuse_ || ambiance_)) temp_ = 0;
        }
        break;
      case 6:  // 🍄 champignon : RVB
        if (rgb_) {
          // déjà allumé : rien (le RVB ne se modifie pas)
        } else {
          if (!liseuse_ && !ambiance_) {
            rgb_ = true;             // aucun blanc -> allume RVB seul
          } else {
            liseuse_ = false;        // au moins un blanc -> éteint blancs + RVB
            ambiance_ = false;
            rgb_ = true;
          }
        }
        break;
      case 5:  // ⬆️ gauche-haut : luminosité +
        if (lum_ < 10) lum_++;
        break;
      case 4:  // ⬇️ gauche-bas : luminosité -
        if (lum_ > 1) lum_--;
        break;
      case 3:  // ➡️ droite : température (sauf si RVB allumé)
        if (!rgb_) temp_ = (temp_ + 1) % 3;   // chaude->jour->froide->chaude
        break;
      default:
        return;
    }
    report_state();
  }

  // ----- Remontée d'état vers HA -----
  void report_state() {
    if (cb_liseuse) cb_liseuse(liseuse_);
    if (cb_ambiance) cb_ambiance(ambiance_);
    if (cb_rgb) cb_rgb(rgb_);
    if (cb_temp) cb_temp(temp_);
    if (cb_lum) cb_lum(lum_);
    if (cb_etat) {
      std::string s;
      if (rgb_) s += "RVB";
      else {
        if (liseuse_) s += "Liseuse";
        if (ambiance_) s += (s.empty() ? "" : "+") + std::string("Ambiance");
      }
      if (s.empty()) s = "Eteinte";
      cb_etat(s);
    }
  }

  // ----- Tâche commandes HA (cœur 0) : n'attend pas, boucle paresseuse -----
  static void routerTaskStatic(void *arg) {
    reinterpret_cast<ShroommateComponent *>(arg)->routerTask();
  }
  void routerTask() {
    while (1) {
      if (pending_) {
        int c = pending_;
        pending_ = 0;
        // pendant l'émission on coupe le relais ISR (on pilote G18 nous-mêmes)
        detachInterrupt(PIN_IN);
        emit_command(c);
        // réactive le relais : le flux de garde du PCB reprend sur G18.
        // PAS de silence artificiel : la carte LED agit au RELÂCHEMENT,
        // elle doit voir le retour immédiat aux trames normales (comme un
        // appui humain qui relâche). Un trou de 1200 ms la faisait
        // déclencher 2 fois (allumer PUIS éteindre).
        attachInterruptArg(PIN_IN, &ShroommateComponent::isrPassthroughStatic,
                           (void *)0x3FF44000, CHANGE);
        delay(POST_CMD_MS);   // latence carte LED, flux normal actif pendant ce temps
      }
      vTaskDelay(pdMS_TO_TICKS(2));   // paresseux : l'ISR fait le relais en continu
    }
  }

  // ----- Émission RMT matérielle (indéformable par le WiFi) -----
  // La boucle logicielle digitalWrite+delayMicroseconds est préemptée par le
  // WiFi : des trous dans la rafale -> la carte LED compte chaque fragment comme
  // un appui (1 clic HA -> 2-4 DETECT). Le module RMT TX déroule la séquence
  // completa à la µs près sans CPU. On prépare les items pour :
  //   13 trames cran long (appui maintenu) + 5 trames normales (relâchement)
  // et le matériel les joue d'un trait.
  static rmt_item32_t make_rmt_item(int l0, int d0, int l1, int d1) {
    rmt_item32_t it;
    it.val = ((uint32_t)d0 & 0x7FFF) | (((uint32_t)l0 & 1u) << 15) |
             (((uint32_t)d1 & 0x7FFF) << 16) | (((uint32_t)l1 & 1u) << 31);
    return it;
  }

  // remplissage du buffer : trame n = L(bas 9718) + 8 crans (296) séparés par
  // 7 bas (890) = 16 symboles = 8 items RMT (2 symboles par item)
  void fill_command_items(int long_cran) {
    int idx = 0;
    for (int n = 0; n < 13; n++) {          // appui maintenu : cran long
      for (int i = 0; i < NFRAME; i += 2) {
        int dv0 = (i == 0) ? L_US : B_US;    // bas (L au début, séparateur ensuite)
        // le cran long est le HAUT qui suit le bas d'index i :
        // cran p = symbole 2*(p-1)+1 (impair) -> son item est celui avec i=2*(p-1)
        int dv1 = (i == 2 * (long_cran - 1)) ? HL_US : H_US;
        cmd_items_[idx++] = make_rmt_item(0, dv0, 1, dv1);
      }
    }
    for (int n = 0; n < 5; n++) {           // relâchement : trames normales
      for (int i = 0; i < NFRAME; i += 2) {
        int dv0 = (i == 0) ? L_US : B_US;
        cmd_items_[idx++] = make_rmt_item(0, dv0, 1, H_US);
      }
    }
    cmd_len_ = idx;
  }

  void emit_command(int long_cran) {
    fill_command_items(long_cran);
    // Ordre canonique IDF : rmt_config() PUIS rmt_driver_install().  On ne peut
    // pas garder le RMT configuré en permanence : la matrice GPIO de G18 doit
    // rester sur GPIO_OUT entre les commandes pour que l'ISR passthrough pilote
    // la pin -> config/install/écriture puis uninstall à chaque émission.
    rmt_config_t r = {};
    r.rmt_mode = RMT_MODE_TX;
    r.channel = RMT_CH;
    r.gpio_num = (gpio_num_t)PIN_OUT;
    r.clk_div = 80;   // 80 MHz / 80 = 1 MHz -> 1 tick = 1 µs
    r.mem_block_num = 4;   // 4×64 = 256 items, on en utilise 144
    r.tx_config.loop_en = false;
    r.tx_config.carrier_en = false;
    r.tx_config.idle_output_en = true;
    r.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
    esp_err_t ec = rmt_config(&r);
    if (ec != ESP_OK)
      ESP_LOGD(TAG, "RMT config err=%d", (int)ec);
    // diagnostic : matrice GPIO de G18 — 0x100=GPIO simple, sinon signal RMT
    uint32_t fsel = GPIO.func_out_sel_cfg[PIN_OUT].func_sel;
    ESP_LOGD(TAG, "RMT cfg_pin=%d func_sel=0x%x", PIN_OUT, fsel);
    // rmt_config() reconfig le GPIO en sortie RMT et PEUT désactiver
    // l'interruption de capture -> on la ré-attache avant d'émettre
    attachInterruptArg(PIN_OUT, &isrCaptureStatic, nullptr, CHANGE);
    int nh0 = (int)cap_head;
    ec = rmt_driver_install(RMT_CH, 0, 0);
    if (ec != ESP_OK)
      ESP_LOGD(TAG, "RMT install err=%d", (int)ec);
    // écrit et attend la fin : la séquence est jouée par le matériel, sans
    // risque de préemption pendant l'émission
    ec = rmt_write_items(RMT_CH, cmd_items_, cmd_len_, true);
    if (ec != ESP_OK)
      ESP_LOGD(TAG, "RMT write err=%d", (int)ec);
    int nh = (int)cap_head;
    ESP_LOGD(TAG, "RMT emit done len=%d cap=%d->%d delta=%d", cmd_len_, nh0, nh, nh - nh0);
    rmt_driver_uninstall(RMT_CH);
    // rend la pin au mode GPIO OUTPUT (le RMT avait routé la matrice vers lui)
    pinMode(PIN_OUT, OUTPUT);
    digitalWrite(PIN_OUT, LOW);
  }

  // ----- Détection d'appuis + commandes HA (cœur 1) -----
  // SEULE source de vérité : G18, capturé par ISR matériel (isrCaptureStatic).
  // La tâche décode les trames depuis cap_time/cap_lvl : chaque intervalle a
  // une durée horodatée à la µs par l'interruption -> indéformable par le WiFi.
  // Tout ce qui circule sur G18 (appui physique relayé par l'ISR OU commande HA
  // émise par routerTask) est ce que la lampe reçoit -> on applique la machine
  // à états une seule fois ici.
  //
  // Anti-double : une commande (physique ~200 ms / HA ~500 ms) répète la même
  // trame avec cran long. On confirme après 3 trames identiques consécutives,
  // on applique, puis on BLOQUE la même position jusqu'au retour au flux
  // normal (trame sans cran long) -> une seule application par commande.
  static void detectTaskStatic(void *arg) {
    reinterpret_cast<ShroommateComponent *>(arg)->detectTask();
  }
  void detectTask() {
    uint32_t rd = 0;              // prochain événement du buffer à traiter
    bool have_prev = false;       // 1er événement = point de départ, pas de durée
    uint32_t prev_t = 0;
    bool prev_lvl = false;
    int cran = 0;
    int frame_long_pos = -1;    // position du cran long dans la trame courante (-1 = aucun)
    int confirm_pos = -1;       // position du cran long confirmé en cours
    int confirm_count = 0;      // nb de trames consécutives avec ce cran long
    uint32_t confirm_start = 0; // millis() au début de la séquence
    int last_pos = -1;          // dernière position appliquée
    bool blocked = false;       // bloqué sur last_pos tant que pas revenu à la normale
    while (1) {
      uint32_t n = cap_head - rd;
      if (n == 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
        continue;
      }
      if (n > CAP_N - 2)
        n = CAP_N - 2;          // ne jamais traiter au-delà du buffer (anti-wrap)

      for (uint32_t k = 0; k < n; k++) {
        uint32_t idx = rd & (CAP_N - 1);
        uint32_t t = cap_time[idx];
        bool lvl = (cap_lvl[idx] != 0);
        rd++;

        if (!have_prev) {
          have_prev = true;
          prev_t = t;
          prev_lvl = lvl;
          continue;
        }
        // intervalle [prev_t, t[ pendant lequel G18 était à prev_lvl
        uint32_t dur = t - prev_t;
        bool lv = prev_lvl;
        prev_t = t;
        prev_lvl = lvl;

        if (!lv) {  // intervalle BAS
          if (dur >= T_LONG_BAS) {
            // fin d'une trame : évalue la trame qui vient de se terminer
            if (frame_long_pos >= 3 && frame_long_pos <= 8) {
              uint32_t now = millis();
              if (frame_long_pos == confirm_pos && (now - confirm_start <= 300)) {
                confirm_count++;   // même cran long, trame suivante
              } else {
                confirm_pos = frame_long_pos;   // nouveau cran long : repart à 1
                confirm_count = 1;
                confirm_start = now;
              }
              if (confirm_count >= 3) {
                // - pos différente de la dernière appliquée, OU
                // - pas bloqué (le flux a repris son cours normal depuis :
                //   le re-arm se fait par l'observation d'une trame normale,
                //   PAS par un timeout qui bloquerait un vrai 2e appui rapide)
                if (frame_long_pos != last_pos || !blocked) {
                  // commande réelle (3 trames identiques) -> machine à états
                  ESP_LOGD(TAG, "DETECT G18 pos=%d (confirm=%d)", frame_long_pos,
                           confirm_count);
                  apply_state(frame_long_pos);
                  if (note_press) note_press(frame_long_pos);
                  last_pos = frame_long_pos;
                  blocked = true;    // ne re-applique pas la même position
                }
                confirm_count = 0;   // attend la prochaine séquence
              }
            } else {
              // trame normale (pas de cran long) : flux normal -> re-arm
              confirm_count = 0;
              confirm_pos = -1;
              blocked = false;
            }
            frame_long_pos = -1;    // nouvelle trame
            cran = 0;
          }
          // bas court = séparateur, le cran suivant est le même
        } else {  // intervalle HAUT = un cran
          int pos = cran + 1;
          if (pos >= 3 && pos <= 8 && dur >= T_LONG_CRAN) {
            frame_long_pos = pos;   // cette trame porte un cran long de bouton
          }
          cran++;
          if (cran > 32) cran = 0;  // protection : se resynchronise au L suivant
        }
      }
      vTaskDelay(pdMS_TO_TICKS(0));   // cède sans perdre le rythme
    }
  }
};

ShroommateComponent *ShroommateComponent::instance_ = nullptr;

// définition hors-classe (C++ du SDK : constexpr static tableau nécessite une
// définition si son adresse/élément est pris -> sinon 'undefined reference to FRAME')
constexpr uint16_t ShroommateComponent::FRAME[NFRAME];

}  // namespace shroommate
}  // namespace esphome