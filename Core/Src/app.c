#include "app.h"
#include "gnss.h"
#include "mag.h"
#include "imu_port.h"
#include "north_calibration.h"
#include "main.h"
#include "navigator.h"
#include "power.h"
#include <math.h>
#include <inttypes.h>
#include <stdio.h>

extern UART_HandleTypeDef huart2;
static UART_HandleTypeDef gps;
static volatile uint8_t ring[2048];
static volatile unsigned head, tail;
static volatile uint32_t received, errors, dropped;

/* One live measurement per boot: 10 s settling, then 10 s processing.
   Sensor reads/printing are outside the timed calls; IRQ time is included. */
static struct {
  uint64_t cycles[2];
  uint32_t calls[2], since;
  unsigned stage; /* 0: settling, 1: measuring, 2: finished */
} profile;

static void profile_add(unsigned sensor, uint32_t cycles) {
  if (profile.stage != 1) return;
  profile.cycles[sensor] += cycles;
  ++profile.calls[sensor];
}

static void profile_update(bool ready, uint32_t now) {
  if (profile.stage == 2) return;
  if (!ready) {
    profile.since=profile.stage=0;
    for (unsigned i=0;i<2;++i) { profile.cycles[i]=0; profile.calls[i]=0; }
    return;
  }
  if (!profile.since) profile.since=now;
  if ((uint32_t)(now-profile.since)<10000) return;
  if (profile.stage==0) {
    profile.stage=1; profile.since=now;
    printf("# PROFILE measuring live processing for 10 s\r\n");
    return;
  }
#ifdef FIND_HOME_GYRO_ONLY
  const char *algorithm="A";
  bool enough=profile.calls[0]>=500;
#else
  const char *algorithm="B";
  bool enough=profile.calls[0]>=500 && profile.calls[1]>=400;
#endif
  if (!enough) { profile_update(false,now); return; }
  profile.stage=2;
  printf("PROFILE,%s,hz=%" PRIu32 ",elapsed_ms=%" PRIu32
         ",imu_calls=%" PRIu32 ",imu_cycles=%" PRIu64
         ",mag_calls=%" PRIu32 ",mag_cycles=%" PRIu64 "\r\n",
         algorithm,SystemCoreClock,now-profile.since,
         profile.calls[0],profile.cycles[0],profile.calls[1],profile.cycles[1]);
}

/* One producer (ISR), one consumer (main); never print or use I2C in the ISR. */
void USART3_IRQHandler(void) {
  uint32_t status = USART3->ISR;
  bool faulty = (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0;
  if (faulty) {
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
    ++errors;
  }
  if (status & USART_ISR_RXNE) {
    uint8_t byte = (uint8_t)USART3->RDR;
    ++received;
    if (faulty) return;
    unsigned next = (head+1) % sizeof ring;
    if (next == tail) ++dropped;
    else { ring[head] = byte; head = next; }
  }
}

static void uart_init(void) {
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_11; /* PC11: USART3_RX; PC10/TX deliberately unused. */
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Alternate = GPIO_AF7_USART3;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOC, &gpio);
  gps.Instance = USART3;
  gps.Init.BaudRate = 115200;
  gps.Init.WordLength = UART_WORDLENGTH_8B;
  gps.Init.StopBits = UART_STOPBITS_1;
  gps.Init.Parity = UART_PARITY_NONE;
  gps.Init.Mode = UART_MODE_RX;
  gps.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  gps.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&gps) != HAL_OK) Error_Handler();
  USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
  USART3->RQR = USART_RQR_RXFRQ;
  HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  SET_BIT(USART3->CR3, USART_CR3_EIE);
  SET_BIT(USART3->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
}

static bool mag_read_reg(void *context, uint8_t reg, uint8_t *data, uint16_t size) {
  return HAL_I2C_Mem_Read(context, 0x2c << 1, reg, I2C_MEMADD_SIZE_8BIT, data, size, 5) == HAL_OK;
}

static bool mag_write_reg(void *context, uint8_t reg, uint8_t value) {
  return HAL_I2C_Mem_Write(context, 0x2c << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 5) == HAL_OK;
}

#ifndef FIND_HOME_GYRO_ONLY
static bool start_compass(const mag_bus_t *bus) {
  mag_check_t check;
  bool ready = mag_init(bus, &check);
  if (ready) printf("# MAG init=1 address=2c CTRL1=05 CTRL2=08 AXIS=06; raw XYZ active\r\n");
  else printf("# MAG init=0 op=%c reg=%02x expected=%02x actual=%02x; no compass samples\r\n",
              check.operation, check.reg, check.expected, check.actual);
  return ready;
}
#endif

static void nav_record(const navigator_t *n, const gnss_t *g, uint32_t now) {
  matrix_frame_t frame = navigator_display(n,now);
  printf("NAV,%" PRIu32 ",%s,home_lat_e7=%" PRId32 ",home_lon_e7=%" PRId32
         ",lat_e7=%" PRId32 ",lon_e7=%" PRId32 ",distance_cm=%" PRId32
         ",bearing_mdeg=%" PRId32 ",relative_mdeg=%" PRId32
         ",samples=%u,sat=%u,hdop_x100=%u,home=%u,declination_mdeg=%ld,red=%u,green=%u\r\n",
         now,navigator_status(n),n->home_lat,n->home_lon,g->lat_e7,g->lon_e7,
         n->position_valid ? (int32_t)(n->distance*100) : -1,
         n->position_valid ? (int32_t)(n->bearing*1000) : INT32_MIN,
         n->position_valid && n->heading_valid ? (int32_t)(n->relative*1000) : INT32_MIN,
         n->count,g->satellites,g->hdop_x100,(unsigned)n->home_valid,
         (long)(n->declination*1000),(unsigned)frame.red,(unsigned)frame.green);
}

void app_run(void) {
  setvbuf(stdout, NULL, _IONBF, 0);
  huart2.Init.BaudRate = 460800;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
  printf("# SENSOR v7: GPS 115200, USB 460800; MAG + IMU + FUSE + NAV\r\n");
  navigator_t nav;
  navigator_init(&nav,(float)FIND_HOME_DECLINATION_DEG);
  printf("# NAVIGATOR Enter/r: capture home, cancel capture, or sleep; wake with board Enter\r\n");
  printf("# Declination east-positive mdeg=%ld; home is RAM-only and clears on reset\r\n",
         (long)(nav.declination*1000));
  printf("# Calibration=" NORTH_CALIBRATION_ID "\r\n");
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  printf("# PROFILE build=" FIND_HOME_BUILD " cpu_hz=%" PRIu32
         "; live profile: 10 s tracking then 10 s measuring; processing only, IRQ time included\r\n",SystemCoreClock);
  mag_bus_t bus = {&hi2c1, mag_read_reg, mag_write_reg, HAL_Delay};
#ifdef FIND_HOME_GYRO_ONLY
  bool mag_ready = false;
  (void)mag_suspend(&bus); /* Optional attached compass: stop sampling; never read heading. */
  nav.declination = 0; /* A is manually aligned to true north. */
  printf("# ALGORITHM A: no compass; face TRUE north at first Enter; IMU tracks through standby\r\n");
#else
  bool mag_ready = start_compass(&bus);
  printf("# ALGORITHM B: quaternion IMU + compass; STOP2 standby\r\n");
#endif
  imu_bus_t imu_bus = imu_port_init();
  north_t north;
  north_init(&north, &north_calibration);
  north_reference(&north); /* Bias is measured automatically once after reset. */
  imu_port_display((matrix_frame_t){.red=0x525});
  imu_config_t config;
  bool imu_ready = imu_init(&imu_bus, &config);
  printf("# IMU init=%u ID=%02x expected=71\r\n", (unsigned)imu_ready, config.id);
  uart_init();
  uint32_t imu_sequence = 0, reference = 0, attitude_reference = 0, changed = HAL_GetTick();
  GPIO_PinState previous = GPIO_PIN_SET, stable = GPIO_PIN_SET;
  gnss_t g = {0};
  uint32_t last = HAL_GetTick(), prior_faults = 0;
  uint32_t mag_tick = last, mag_sequence = 0, mag_errors = 0, mag_overflows = 0;
  uint32_t fusion_tick = last, prior_reference = 0;
  while (1) {
    uint32_t faults = errors + dropped;
    if (faults != prior_faults) {
      printf("# RX_LOSS errors=%" PRIu32 " dropped=%" PRIu32 "\r\n", errors, dropped);
      g.collecting = g.valid = false; g.ubx_phase = 0;
      tail = head; prior_faults = faults;
    }
    while (tail != head) {
      uint8_t byte=ring[tail]; tail=(tail+1)%sizeof ring;
      gnss_feed(&g,byte,HAL_GetTick());
    }
    uint8_t command;
    if (HAL_UART_Receive(&huart2, &command, 1, 0) == HAL_OK) {
      if (command == 'r') ++reference;
    }
    uint32_t now = HAL_GetTick();
    GPIO_PinState pressed = HAL_GPIO_ReadPin(BTN_ENTER_GPIO_Port, BTN_ENTER_Pin);
    if (pressed != previous) { previous = pressed; changed = now; }
    if (pressed != stable && (uint32_t)(now-changed) >= 30) {
      stable = pressed;
      if (stable == GPIO_PIN_RESET) ++reference;
    }
    if (reference != prior_reference) {
      nav_state_t before = nav.state;
      navigator_press(&nav,&g,now);
      if (before == NAV_IDLE && nav.state == NAV_CAPTURE) {
        profile_update(false,now);
        attitude_reference = reference;
#ifdef FIND_HOME_GYRO_ONLY
        north_manual_reference(&north);
#else
        north_reference(&north);
#endif
      }
      prior_reference = reference;
    }
    if (imu_ready) {
      imu_sample_t sample;
      int result = imu_read(&imu_bus, &sample);
      if (result < 0) {
        printf("# ERROR IMU SPI read; reset board\r\n");
        imu_ready = false;
      }
      if (result > 0) {
        uint32_t tick = HAL_GetTick();
        bool had_bias = north.imu.bias_valid;
        uint32_t start=DWT->CYCCNT;
        north_imu(&north, &sample, tick);
        uint32_t cycles = DWT->CYCCNT-start;
        if (!had_bias && north.imu.bias_valid)
          printf("# BIAS sensor_mdps=%ld,%ld,%ld; retained until reset\r\n",
                 (long)(north.imu.bias_raw[0]*17.5f),(long)(north.imu.bias_raw[1]*17.5f),
                 (long)(north.imu.bias_raw[2]*17.5f));
        profile_add(0,cycles);
        printf("IMU,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%d,%d,%d,%d,%d,%d\r\n",
               HAL_GetTick(), imu_sequence++, attitude_reference, sample.accel[0], sample.accel[1],
               sample.accel[2], sample.gyro[0], sample.gyro[1], sample.gyro[2]);
      }
    }
    if (mag_ready && (uint32_t)(now-mag_tick) >= 10) {
      mag_tick = now;
      mag_sample_t sample;
      int result = mag_read(&bus, &sample);
      if (result < 0) ++mag_errors;
      if (result == 2) ++mag_overflows;
      if (result > 0) {
        uint32_t tick = HAL_GetTick();
        uint32_t start=DWT->CYCCNT;
        north_mag(&north, &sample, tick);
        uint32_t cycles = DWT->CYCCNT-start;
        if (!north.mag_used) profile_update(false,tick);
        else profile_add(1,cycles);
        printf("MAG,%" PRIu32 ",%" PRIu32 ",%d,%d,%d,%u\r\n", now, mag_sequence++,
               sample.xyz[0], sample.xyz[1], sample.xyz[2], sample.status);
      }
    }
    now = HAL_GetTick();
    north_state_t heading = north_state(&north,now);
    bool heading_ok = heading == NORTH_TRACKING || heading == NORTH_COASTING;
    profile_update(heading == NORTH_TRACKING && nav.state != NAV_SLEEP &&
                   nav.state != NAV_SLEEP_NOTICE,now);
    /* Saving home must not finish before the first stationary bias measurement. */
    if (nav.state != NAV_CAPTURE || north.imu.bias_valid)
      navigator_update(&nav,&g,heading_ok ? north.fused : NAN,heading == NORTH_COASTING,now);
    imu_port_display(navigator_display(&nav,now));
    if ((uint32_t)(now-fusion_tick) >= 100) {
      fusion_tick = now;
      uint32_t bias_ms = north.imu.bias_valid ? 2000 :
          north.imu.state == HEADING_CALIBRATING && north.imu.count ? now-north.imu.start : 0;
      if (bias_ms > 2000) bias_ms = 2000;
      printf("FUSE,%" PRIu32 ",%s,%" PRId32 ",%" PRId32 ",%" PRId32 ",%u,%u,%" PRIu32 "\r\n",
             now, north_state_name(north_state(&north, now)),
             north.aligned ? (int32_t)(north.gyro*1000) : INT32_MIN,
             north.compass_valid && (uint32_t)(now-north.mag_tick) <= 100 ?
                 (int32_t)(north.compass*1000) : INT32_MIN,
             north.aligned ? (int32_t)(north.fused*1000) : INT32_MIN,
             nav.sector, (unsigned)(north.mag_used && (uint32_t)(now-north.mag_tick) <= 100), bias_ms);
      nav_record(&nav,&g,now);
    }
    if ((uint32_t)(now-last) >= 1000) {
      const char *state = !received ? "NO_DATA" : gnss_fresh(&g,now) ? "FIX" : g.valid ? "STALE" : "NO_FIX";
      printf("GNSS,%" PRIu32 ",%s,lat_e7=%" PRId32 ",lon_e7=%" PRId32
             ",quality=%u,sat=%u,hdop_x100=%u,age_ms=%" PRIu32
             ",uart_errors=%" PRIu32 ",dropped=%" PRIu32 "\r\n",
             now,state,g.lat_e7,g.lon_e7,g.quality,g.satellites,g.hdop_x100,
             g.fixes ? (uint32_t)(now-g.updated) : UINT32_MAX,errors,dropped);
      last=now;
    }
#ifndef FIND_HOME_GYRO_ONLY
    if (nav.state == NAV_SLEEP) {
      nav_record(&nav,&g,now);
      printf("# POWER entering STOP2; GNSS stays powered; board Enter wakes\r\n");
      HAL_NVIC_DisableIRQ(USART3_IRQn);
      CLEAR_BIT(USART3->CR1,USART_CR1_UE);
      HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
      power_sleep(&imu_bus,&bus);
      /* Discard all pre-sleep input, position and attitude. RAM home survives. */
      head = tail = 0; g = (gnss_t){0};
      imu_bus = imu_port_init();
      imu_ready = imu_init(&imu_bus,&config);
      mag_ready = start_compass(&bus);
      uart_init();
      printf("# RX_LOSS wake; discarded sleep input; IMU init=%u\r\n",(unsigned)imu_ready);
      now = HAL_GetTick();
      navigator_press(&nav,&g,now);
      north_reference(&north);
      ++reference; prior_reference = reference;
      attitude_reference = reference;
      previous = stable = GPIO_PIN_RESET; changed = now;
      last = mag_tick = fusion_tick = now;
    }
#endif
    __WFI(); /* Active-mode idle: next UART byte or 1 ms SysTick resumes polling. */
  }
}
