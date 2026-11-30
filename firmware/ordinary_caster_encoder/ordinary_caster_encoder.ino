// Seeed Studio XIAO ESP32-C6, Arduino ESP32 core 3.3.2 / ESP-IDF 5.5.
// Passive ordinary caster wheel encoder; GPIO0/1 must NEVER drive the sensors.
#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_arduino_version.h>
#include <esp_idf_version.h>
#include <esp_intr_alloc.h>
#include <esp_timer.h>
#include <inttypes.h>
#include <soc/gpio_struct.h>

#include "encoder_math.h"

#if !CONFIG_IDF_TARGET_ESP32C6
#error "Select esp32:esp32:XIAO_ESP32C6; this project is for ESP32-C6."
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable USB CDC On Boot for USB serial telemetry."
#endif

static constexpr int HALL_A_GPIO = 0;  // XIAO ESP32-C6 D0 / Hall A OUT
static constexpr int HALL_B_GPIO = 1;  // XIAO ESP32-C6 D1 / Hall B OUT
static constexpr int COUNTS_PER_REV = 128;
static constexpr int DIRECTION_SIGN = -1;  // Owner's tested forward turn is positive.
static constexpr uint32_t REPORT_INTERVAL_US = 20000;
static constexpr uint64_t SPEED_STOP_TIMEOUT_US = 3000000;  // Increase for <0.15625 RPM.
static constexpr uint64_t SPEED_STOP_MIN_US = 200000;
static constexpr uint32_t SPEED_STOP_PERIODS = 3;
static constexpr unsigned long SERIAL_BAUD = 115200;
static constexpr int PCNT_LIMIT = 30000;
static constexpr bool USE_INTERNAL_PULLUPS = false;  // External 4.7 kOhm to 3V3.
static constexpr char FIRMWARE_VERSION[] = "1.1.1";
static constexpr double RADIANS_PER_REV = 6.283185307179586476925286766559;
static_assert(DIRECTION_SIGN == 1 || DIRECTION_SIGN == -1, "DIRECTION_SIGN must be +1 or -1");
static_assert(COUNTS_PER_REV > 0 && REPORT_INTERVAL_US > 0, "Invalid encoder settings");
static_assert(SPEED_STOP_TIMEOUT_US > REPORT_INTERVAL_US, "Speed timeout must exceed a report interval");
static_assert(SPEED_STOP_MIN_US > REPORT_INTERVAL_US &&
                  SPEED_STOP_MIN_US <= SPEED_STOP_TIMEOUT_US && SPEED_STOP_PERIODS > 0,
              "Invalid adaptive speed timeout settings");
static_assert(D0 == HALL_A_GPIO && D1 == HALL_B_GPIO, "Unexpected XIAO D0/D1 aliases");
static_assert(sizeof(int) == sizeof(uint32_t), "Expected a 32-bit PCNT API int");

static pcnt_unit_handle_t counterUnit = nullptr;
static pcnt_channel_handle_t channelA = nullptr;
static pcnt_channel_handle_t channelB = nullptr;
static portMUX_TYPE counterMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE diagnosticMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t counterBase = 0;  // Defined unsigned modular arithmetic.
static volatile uint32_t invalidTransitions = 0;
static volatile uint8_t previousAb = 0;
static volatile encoder::EdgePeriodState edgeTiming;
static encoder::Position position;
static uint32_t previousInvalid = 0;
static uint64_t invalidTotal = 0;
static uint64_t droppedReports = 0;
static uint64_t snapshotDeferrals = 0;
static uint64_t sampleTimeUs = 0;
static uint64_t previousReportUs = 0;
static uint64_t nextReportUs = 0;
static int64_t previousReportTotal = 0;
static bool counterReady = false;
static bool wasConnected = false;
static bool identityPending = true;
static bool helpPending = false;
static bool zeroPending = false;
static bool zeroAckPending = false;
static uint64_t zeroTimeUs = 0;
static esp_err_t setupError = ESP_OK;
static const char *setupOperation = "none";

// Always inlined: one hardware register sample for both Hall inputs.
static inline __attribute__((always_inline)) uint8_t readAb() {
  const uint32_t inputs = GPIO.in.val;
  return static_cast<uint8_t>((((inputs >> HALL_A_GPIO) & 1U) << 1) |
                              ((inputs >> HALL_B_GPIO) & 1U));
}

static void IRAM_ATTR diagnosticIsr(void *) {
  portENTER_CRITICAL_ISR(&diagnosticMux);
  const uint8_t current = readAb();
  if ((previousAb ^ current) == 3U) {
    invalidTransitions = invalidTransitions + 1U;
    edgeTiming.invalidate();
  } else {
    const int direction = encoder::grayDirection(previousAb, current);
    if (direction != 0) {
      edgeTiming.validEdge(direction, static_cast<uint64_t>(esp_timer_get_time()),
                           SPEED_STOP_TIMEOUT_US, SPEED_STOP_MIN_US, SPEED_STOP_PERIODS);
    }
  }
  previousAb = current;
  portEXIT_CRITICAL_ISR(&diagnosticMux);
}

// PCNT resets its hardware counter at either limit. Only this callback adds
// that limit to the modular base; the driver's signed32 accumulator is unused.
static bool IRAM_ATTR limitIsr(pcnt_unit_handle_t,
                              const pcnt_watch_event_data_t *event, void *) {
  portENTER_CRITICAL_ISR(&counterMux);
  counterBase = counterBase + static_cast<uint32_t>(event->watch_point_value);
  portEXIT_CRITICAL_ISR(&counterMux);
  return false;
}

static bool checked(esp_err_t error, const char *operation) {
  if (error == ESP_OK) {
    return true;
  }
  setupError = error;
  setupOperation = operation;
  return false;
}

#define CONFIGURE(call) do { if (!checked((call), #call)) return false; } while (false)
static bool configureEncoder() {
  gpio_config_t inputs = {};
  inputs.pin_bit_mask = (UINT64_C(1) << HALL_A_GPIO) | (UINT64_C(1) << HALL_B_GPIO);
  inputs.mode = GPIO_MODE_INPUT;
  inputs.pull_up_en = USE_INTERNAL_PULLUPS ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  inputs.pull_down_en = GPIO_PULLDOWN_DISABLE;
  inputs.intr_type = GPIO_INTR_DISABLE;
  CONFIGURE(gpio_config(&inputs));

  pcnt_unit_config_t unitConfig = {};
  unitConfig.low_limit = -PCNT_LIMIT;
  unitConfig.high_limit = PCNT_LIMIT;
  unitConfig.flags.accum_count = false;
  CONFIGURE(pcnt_new_unit(&unitConfig, &counterUnit));
  pcnt_chan_config_t aConfig = {};
  aConfig.edge_gpio_num = HALL_A_GPIO;
  aConfig.level_gpio_num = HALL_B_GPIO;
  CONFIGURE(pcnt_new_channel(counterUnit, &aConfig, &channelA));
  pcnt_chan_config_t bConfig = {};
  bConfig.edge_gpio_num = HALL_B_GPIO;
  bConfig.level_gpio_num = HALL_A_GPIO;
  CONFIGURE(pcnt_new_channel(counterUnit, &bConfig, &channelB));

  // AB = A<<1|B; 00 -> 01 -> 11 -> 10 -> 00 gives +4 counts.
  CONFIGURE(pcnt_channel_set_edge_action(channelA, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                         PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  CONFIGURE(pcnt_channel_set_level_action(channelA, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                          PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
  CONFIGURE(pcnt_channel_set_edge_action(channelB, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                         PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  CONFIGURE(pcnt_channel_set_level_action(channelB, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                          PCNT_CHANNEL_LEVEL_ACTION_KEEP));
  CONFIGURE(pcnt_unit_set_glitch_filter(counterUnit, nullptr));  // No guessed debounce.
  CONFIGURE(pcnt_unit_add_watch_point(counterUnit, -PCNT_LIMIT));
  CONFIGURE(pcnt_unit_add_watch_point(counterUnit, PCNT_LIMIT));
  pcnt_event_callbacks_t callbacks = {};
  callbacks.on_reach = limitIsr;
  CONFIGURE(pcnt_unit_register_event_callbacks(counterUnit, &callbacks, nullptr));

  // PCNT channel setup enables pulls. Restore the explicitly selected wiring.
  for (const int pin : {HALL_A_GPIO, HALL_B_GPIO}) {
    CONFIGURE(gpio_set_pull_mode(static_cast<gpio_num_t>(pin),
                                USE_INTERNAL_PULLUPS ? GPIO_PULLUP_ONLY : GPIO_FLOATING));
  }
  // Arduino's default GPIO ISR trampoline is not IRAM safe in this core.
  // Install the IDF service directly and use a tiny IRAM handler instead.
  CONFIGURE(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
  previousAb = readAb();
  CONFIGURE(gpio_set_intr_type(static_cast<gpio_num_t>(HALL_A_GPIO), GPIO_INTR_ANYEDGE));
  CONFIGURE(gpio_set_intr_type(static_cast<gpio_num_t>(HALL_B_GPIO), GPIO_INTR_ANYEDGE));
  CONFIGURE(gpio_isr_handler_add(static_cast<gpio_num_t>(HALL_A_GPIO), diagnosticIsr, nullptr));
  CONFIGURE(gpio_isr_handler_add(static_cast<gpio_num_t>(HALL_B_GPIO), diagnosticIsr, nullptr));
  CONFIGURE(pcnt_unit_enable(counterUnit));
  CONFIGURE(pcnt_unit_clear_count(counterUnit));  // Only at startup, before counting.
  CONFIGURE(pcnt_unit_start(counterUnit));
  return true;
}
#undef CONFIGURE

static bool sampleCounter() {
  // Never hold our mux over the driver's read: pending limit IRQs must run.
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    uint32_t before, after;
    portENTER_CRITICAL(&counterMux);
    before = counterBase;
    portEXIT_CRITICAL(&counterMux);
    int hardwareCount = 0;
    if (pcnt_unit_get_count(counterUnit, &hardwareCount) != ESP_OK) {
      ++snapshotDeferrals;
      return false;
    }
    portENTER_CRITICAL(&counterMux);
    after = counterBase;
    portEXIT_CRITICAL(&counterMux);
    if (before != after) {
      continue;
    }
    const uint32_t current = before + static_cast<uint32_t>(hardwareCount);
    if (position.observe(current, PCNT_LIMIT / 2)) {
      sampleTimeUs = static_cast<uint64_t>(esp_timer_get_time());
      return true;
    }
    // Hardware may have reset at a limit while its IRQ is still pending.
    // Retry next loop. Fewer than 15000 real counts must occur between accepted
    // snapshots; at the nominal 1 ms loop this is >7 million RPM at 128 CPR.
    break;
  }
  ++snapshotDeferrals;
  return false;
}

static bool sendLine(const char *line, int length) {
  // One task writes USB; require room for the complete record. Never flush or
  // wait for a host. Counting and snapshot extension continue when unplugged.
  if (length <= 0 || !Serial || Serial.availableForWrite() < length) {
    return false;
  }
  return Serial.write(reinterpret_cast<const uint8_t *>(line), length) ==
         static_cast<size_t>(length);
}

static void sendIdentity() {
  char line[768];
  const int length = snprintf(line, sizeof(line),
      "# ID,firmware=%s,board=XIAO_ESP32C6,core=%s,idf=%s,decoder=PCNT_X4,"
      "A_GPIO=%d,B_GPIO=%d,CPR=%d,direction_sign=%d,report_us=%" PRIu32
      ",baud=%lu,ready=%d,snapshot_deferrals=%" PRIu64
      ",schema=2,speed_estimator=edge_period_age,stop_timeout_us=%" PRIu64
      ",stop_min_us=%" PRIu64 ",stop_periods=%" PRIu32 "\n",
      FIRMWARE_VERSION, ESP_ARDUINO_VERSION_STR, esp_get_idf_version(),
      HALL_A_GPIO, HALL_B_GPIO, COUNTS_PER_REV, DIRECTION_SIGN, REPORT_INTERVAL_US,
      SERIAL_BAUD, counterReady, snapshotDeferrals, SPEED_STOP_TIMEOUT_US,
      SPEED_STOP_MIN_US, SPEED_STOP_PERIODS);
  if (length > 0 && static_cast<size_t>(length) < sizeof(line) && sendLine(line, length)) {
    identityPending = false;
  }
}

static void handleCommands() {
  // Bound command processing so a continuously writing host cannot starve us.
  for (unsigned count = 0; count < 32 && Serial.available() > 0; ++count) {
    switch (Serial.read()) {
      case 'z': case 'Z': zeroPending = counterReady; break;
      case 'i': case 'I': identityPending = true; break;
      case 'h': case 'H': case '?': helpPending = true; break;
      default: break;
    }
  }
}

static void sendPendingMessages() {
  if (identityPending) {
    sendIdentity();
    return;
  }
  if (!counterReady) {
    char line[512];
    const int length = snprintf(line, sizeof(line), "# ERROR,operation=%s,error=%s\n",
                                setupOperation, esp_err_to_name(setupError));
    if (length > 0 && static_cast<size_t>(length) < sizeof(line)) {
      sendLine(line, length);
    }
    return;
  }
  if (zeroAckPending) {
    char line[80];
    const int length = snprintf(line, sizeof(line), "# ZERO,t_us=%" PRIu64 ",count=0\n", zeroTimeUs);
    if (sendLine(line, length)) {
      zeroAckPending = false;
    }
    return;
  }
  if (helpPending) {
    static const char help[] =
        "# HELP,z=zero_relative_position,i=identity,h=help; "
        "ENC,t_us,count,angle_rad,rpm,A,B,invalid_transitions,revolutions,direction,dropped_reports,"
        "rpm_window,edge_period_us,edge_age_us,speed_valid\n";
    if (sendLine(help, sizeof(help) - 1)) {
      helpPending = false;
    }
  }
}

static void report() {
  if (sampleTimeUs < nextReportUs) {
    return;
  }
  uint32_t diagnostic;
  encoder::EdgePeriodSnapshot edges;
  portENTER_CRITICAL(&diagnosticMux);
  diagnostic = invalidTransitions;
  edges = edgeTiming.snapshot();
  // Timestamp after the coherent ISR snapshot, so edge age cannot underflow
  // if an edge arrived after the earlier PCNT sample.
  const uint64_t reportTimeUs = static_cast<uint64_t>(esp_timer_get_time());
  portEXIT_CRITICAL(&diagnosticMux);
  // Preserve the 50 Hz phase despite task/timestamp jitter. If late, skip
  // expired deadlines instead of emitting a burst or accumulating drift.
  nextReportUs += ((reportTimeUs - nextReportUs) / REPORT_INTERVAL_US + 1) * REPORT_INTERVAL_US;
  const uint64_t elapsedUs = reportTimeUs - previousReportUs;
  const int64_t total = position.total();
  const int64_t delta = (total - previousReportTotal) * DIRECTION_SIGN;
  const int64_t relative = position.relative(DIRECTION_SIGN);
  const double revolutions = static_cast<double>(relative) / COUNTS_PER_REV;
  const double rpmWindow = encoder::rpmFromDelta(delta, elapsedUs, COUNTS_PER_REV);
  const encoder::PeriodSpeed speed = encoder::estimatePeriodSpeed(
      edges, reportTimeUs, COUNTS_PER_REV, DIRECTION_SIGN, SPEED_STOP_TIMEOUT_US,
      SPEED_STOP_MIN_US, SPEED_STOP_PERIODS);
  const uint8_t ab = readAb();
  invalidTotal += static_cast<uint32_t>(diagnostic - previousInvalid);
  previousInvalid = diagnostic;
  char line[384];
  const int length = snprintf(line, sizeof(line),
      "ENC,%" PRIu64 ",%" PRId64 ",%.6f,%.6f,%u,%u,%" PRIu64 ",%.6f,%d,%" PRIu64
      ",%.6f,%" PRIu64 ",%" PRIu64 ",%u\n",
      reportTimeUs, relative, revolutions * RADIANS_PER_REV, speed.rpm, (ab >> 1) & 1U, ab & 1U,
      invalidTotal, revolutions, (speed.rpm > 0) - (speed.rpm < 0), droppedReports,
      rpmWindow, edges.periodUs, speed.edgeAgeUs, speed.valid ? 1U : 0U);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(line) || !sendLine(line, length)) {
    ++droppedReports;
  }
  // This baseline advances even if USB is absent: speed remains a real window,
  // while the cumulative count always includes every accepted hardware count.
  previousReportUs = reportTimeUs;
  previousReportTotal = total;
}

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.setTxTimeoutMs(1);  // Bounded fallback if host disconnects during write.
  Serial.begin(SERIAL_BAUD);
  counterReady = configureEncoder();
  sampleTimeUs = static_cast<uint64_t>(esp_timer_get_time());
  previousReportUs = sampleTimeUs;
  nextReportUs = sampleTimeUs + REPORT_INTERVAL_US;
}

void loop() {
  const bool connected = static_cast<bool>(Serial);
  if (connected && !wasConnected) {
    identityPending = true;
  }
  wasConnected = connected;
  handleCommands();
  if (counterReady && sampleCounter()) {
    if (zeroPending) {
      position.zero();
      previousReportUs = sampleTimeUs;
      nextReportUs = sampleTimeUs + REPORT_INTERVAL_US;
      previousReportTotal = position.total();
      zeroTimeUs = sampleTimeUs;
      zeroPending = false;
      zeroAckPending = true;
    }
    report();
  }
  sendPendingMessages();
  delay(1);  // Task yield only; hardware PCNT continues counting.
}
