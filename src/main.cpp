#include "sbus.h"
#include "crossfire.h"

#include "soc/timer_group_struct.h"
#include "driver/periph_ctrl.h"

#include "esp_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/timer.h"

#define DEBUG_LOG

// To debug:
// minicom -D /dev/ttyACM0 -b 115200

#if defined(DEBUG_LOG)
#define LOGGING_UART Serial
#define DBGLN(...) \
  LOGGING_UART.printf(__VA_ARGS__);\
  LOGGING_UART.println("");

#define DBG(...) \
  LOGGING_UART.printf(__VA_ARGS__);

#else
  #define DBGLN(...)
  #define DBG(...)
#endif

#define UART1_RX 10
#define UART1_TX 9
#define UART2_RX 20
#define UART2_TX 21

HardwareSerial SBUSSerial(0);
HardwareSerial CRSFSerial(1);

int rxPin = UART1_RX;
int txPin = UART1_TX;
bfs::SbusRx sbus_rx(&SBUSSerial, rxPin, txPin, true);
//bfs::SbusTx sbus_tx(&Serial1, rxPin, txPin, true);
bfs::SbusData data;

struct LEDState {
  unsigned int mode : 2; // 0 - off, 1 - blinking, etc.
  unsigned int is_on: 1;
  unsigned long switch_time;
};
void led_setup(LEDState& led) {
  #if defined(PIN_LED)
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH); // high - off
  DBGLN("Setting LED on PIN:%d", PIN_LED);

  led.mode = 0;
  led.is_on = 0;
  led.switch_time = 0;
  #endif
}
void led_blinking_on(LEDState& led) {
  #if defined(PIN_LED)
  led.mode = 1;
  #endif
}

void led_blinking_off(LEDState& led) {
  #if defined(PIN_LED)
  led.mode = 0;
  led.switch_time = 0;
  #endif
}

void led_update(LEDState& led) {
  #if defined(PIN_LED)
  if(led.mode == 1) {
    unsigned long msec = millis();
    if(msec - led.switch_time > 500) {
      led.is_on = !led.is_on;
      led.switch_time = msec;
      digitalWrite(PIN_LED, led.is_on?LOW:HIGH);
    }
  } else if(led.mode == 0) {
    if(led.is_on) {
      digitalWrite(PIN_LED, HIGH);
      led.is_on = false;
    }
  }
  #endif
}
#if 0
#if ARDUINO_USB_CDC_ON_BOOT
HWCDC* crsf_serial = &Serial;
#else
HardwareSerial* crsf_serial = &Serial;
#endif
#endif

HardwareSerial* crsf_serial = &CRSFSerial;


CrossfirePulsesData crsf_pulses_data;
int64_t lastGood = 0;
bool bSbusOk = false;
bool bSendFrame = false;

#define TIMER_DIVIDER         (16)  //  Hardware timer clock divider
#define TIMER_SCALE           (TIMER_BASE_CLK / TIMER_DIVIDER)  // convert counter value to seconds
#define TIMER_SCALE_MS        (TIMER_BASE_CLK / (1000*TIMER_DIVIDER))  // convert counter value to seconds


#if 0
#define SBUS_RANGE_MIN 0
#define SBUS_RANGE_MAX 2047 // 0x7FF
// Standard CPPM Channels impulse ranges that SBUS can handle;
#define CPPM_RANGE_MIN 857
#define CPPM_RANGE_MAX 2143

// Conversion from SBUS to internal CPPM parameters;

//#define SBUS_TO_CPPM_CENTER_SHIFT 0 // set to 0 if no shift is needed;
//#define SBUS_TO_CPPM_CENTER_SHIFT +3 // XLite + X4R;
#define SBUS_TO_CPPM_CENTER_SHIFT +20 // Hours + XSR;

//#define SBUS_TO_CPPM_EXTEND_COEFF 1.0 // > 1 - extend CPPM range when converting from SBUS; < 1 - shrink it;
#define SBUS_TO_CPPM_EXTEND_COEFF 0.9945 // Horus + XSR;

// Conversion from internal CPPM to CRSF parameters;

#define CPPM_TO_CRSF_CENTER_SHIFT 0 // set to 0 if no shift is needed;

//#define CPPM_TO_CRSF_EXTEND_COEFF 1.0 //  > 1 - extend CRSF range when converting from CPPM; < 1 - shrink it;
#define CPPM_TO_CRSF_EXTEND_COEFF 1.2593 //  CRSF to Betaflight;

const float SBUS_CENTER = (SBUS_RANGE_MIN+SBUS_RANGE_MAX)/2.0;
const float SBUS_HALF_RANGE = (SBUS_RANGE_MAX-SBUS_RANGE_MIN)/2.0;
const float CPPM_CENTER = (CPPM_RANGE_MAX+CPPM_RANGE_MIN)/2.0;
const float CPPM_HALF_RANGE = (CPPM_RANGE_MAX-CPPM_RANGE_MIN)/2.0;
const float CPPM_HALF_RANGE_CORR = CPPM_HALF_RANGE*SBUS_TO_CPPM_EXTEND_COEFF;
const float CPPM_CENTER_CORR = CPPM_CENTER+SBUS_TO_CPPM_CENTER_SHIFT;
const float SBUS_TO_CPPM_CORR = CPPM_HALF_RANGE_CORR/SBUS_HALF_RANGE;

const float CRSF_CENTER = (CROSSFIRE_RANGE_MIN+CROSSFIRE_RANGE_MAX)/2.0;
const float CRSF_HALF_RANGE = (CROSSFIRE_RANGE_MAX-CROSSFIRE_RANGE_MIN)/2.0;
const float CRSF_HALF_RANGE_CORR = CRSF_HALF_RANGE*CPPM_TO_CRSF_EXTEND_COEFF;
const float CRSF_CENTER_CORR = CRSF_CENTER+CPPM_TO_CRSF_CENTER_SHIFT;
const float CPPM_TO_CRSF_CORR = CRSF_HALF_RANGE_CORR/CPPM_HALF_RANGE;

int16_t sbus_to_cppm(int16_t v) {
	return (uint16_t) round((v - SBUS_CENTER)*SBUS_TO_CPPM_CORR+CPPM_CENTER_CORR);
}

int16_t cppm_to_crsf(int16_t v) {
      return  (int16_t) round((v - CPPM_CENTER) * CPPM_TO_CRSF_CORR+CRSF_CENTER_CORR);
}
#endif

int cnt = 0;
unsigned long orig_ms = 0;
static bool IRAM_ATTR timer_group_isr_callback(void *args)
{
  if(bSbusOk)
    bSendFrame = true;

  if(cnt==1) {
    orig_ms = millis();
  }

  return false;
}



LEDState dev_led;
void setup() {

  #if defined(DEBUG_LOG)
  Serial.begin(115200);
  #endif

  /* Begin the SBUS communication */
  sbus_rx.Begin();
  //sbus_tx.Begin();
//#if defined(ARDUINO_USB_CDC_ON_BOOT)
//  crsf_serial->begin(CROSSFIRE_BAUDRATE);
//#else
  crsf_serial->begin(CROSSFIRE_BAUDRATE, SERIAL_8N1, UART2_RX, UART2_TX, false);
//#endif

  led_setup(dev_led);
  delay(1000);
  DBGLN("HEllo!");

  timer_group_t group = TIMER_GROUP_0;
  timer_idx_t timer  = TIMER_0;
  //int timer_interval_sec = 1;
  int timer_interval_msec = 4;

  #if 1

  timer_config_t config = {
        .alarm_en = TIMER_ALARM_EN,
        .counter_en = TIMER_PAUSE,
        .intr_type = TIMER_INTR_LEVEL,
        .counter_dir = TIMER_COUNT_UP,
        .auto_reload = TIMER_AUTORELOAD_EN,
        .divider = TIMER_DIVIDER
    }; // default clock source is APB
  timer_init(group, timer, &config);

  /* Timer's counter will initially start from value below.
       Also, if auto_reload is set, this value will be automatically reload on alarm */
  timer_set_counter_value(group, timer, 0);

  /* Configure the alarm value and the interrupt on alarm. */
  //timer_set_alarm_value(group, timer, timer_interval_sec * TIMER_SCALE);
  timer_set_alarm_value(group, timer, timer_interval_msec * TIMER_SCALE_MS);
  timer_enable_intr(group, timer);

  timer_isr_callback_add(group, timer, timer_group_isr_callback, 0, 0);
  timer_start(group, timer);

  #endif

  data.failsafe = false;
  data.lost_frame = false;
  data.ch17 = 0;
  data.ch18 = 0;
  for(int i=0; i<bfs::SbusData::NUM_CH; ++i) 
  {
      data.ch[i] = i & 1;
  }

  //sbus_tx.data(data);
  //sbus_tx.Write();
}

//hw_timer_t* timer;


extern int moduleState_counter;

#define DEBUG_OUTPUT_SBUS_CHANNELS 1
void dbg_sbus_channels(const bfs::SbusData& data) {
  if(DEBUG_OUTPUT_SBUS_CHANNELS) {
    /* Display the received data */
    for (int8_t i = 0; i < data.NUM_CH; i++) {
      DBG("%d", data.ch[i]);
      DBG(" ");
      if((i%8) == 0) { DBGLN(""); }
    }
    DBGLN("\r\nlost frame:%d failsafe:%d", data.lost_frame, data.failsafe);
  }
}

unsigned long prev_time = 0;
void loop () {

  #if 1
  if (sbus_rx.Read()) {
    led_blinking_on(dev_led);
    lastGood = millis();
    /* Grab the received data */
    data = sbus_rx.data();
    dbg_sbus_channels(data);

    /* Set the SBUS TX data to the received data */
    //sbus_tx.data(data);
    /* Write the data to the servos */
    //sbus_tx.Write();

    setupPulsesCrossfire(&crsf_pulses_data, &data.ch[0], true);
  } else {
    //DBGLN("no frame");
  }
  #endif

  bSbusOk = millis() - lastGood < 1500 ? true : false;
  if(!bSbusOk) {
    led_blinking_off(dev_led);
    moduleState_counter == CRSF_FRAME_MODELID;
  }

  if(bSendFrame) {
      unsigned long cur_time = millis();
      DBGLN("Send Frame: %d", cur_time - prev_time);
      prev_time = cur_time;
      crsf_serial->write(crsf_pulses_data.pulses, crsf_pulses_data.length);
      bSendFrame = false;
  }

  led_update(dev_led);

}
