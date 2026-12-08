/* Small end-to-end checks, using the actual portable firmware modules. */
#include "north.h"
#include "navigator.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
static const north_calibration_t cal={.accel_scale={1,1,1},.mag_matrix={{1,0,0},{0,1,0},{0,0,1}},.field=50};

static void fix(gnss_t *g,unsigned seconds,uint32_t tick) {
  char body[120],line[140];
  snprintf(body,sizeof body,"GNGGA,1200%02u.00,4723.00000,N,00832.00000,E,1,12,0.8,400,M,47,M,,",seconds);
  unsigned checksum=0;
  for (char *p=body;*p;++p) checksum^=(unsigned char)*p;
  snprintf(line,sizeof line,"$%s*%02X\r\n",body,checksum);
  for (char *p=line;*p;++p) gnss_feed(g,(uint8_t)*p,tick);
}

int check_main(void) {
  north_t b; north_init(&b,&cal); north_reference(&b);
  imu_sample_t s={.accel={0,0,16393},.gyro={10,100,30}};
  mag_sample_t m={.xyz={0,1125,1500},.status=1};
  uint32_t tick=0;
  for (unsigned i=0;i<125;++i,tick+=20) { north_imu(&b,&s,tick); north_mag(&b,&m,tick); }
  CHECK(b.imu.bias_valid && north_state(&b,tick)==NORTH_TRACKING);
  CHECK(fabsf(b.imu.bias_raw[2]-30)<.001f);
  /* Wake: retain bias, discard old orientation, accept motion without 2 s rest. */
  north_reference(&b); tick+=60000;
  s.gyro[2]=1000;
  north_imu(&b,&s,tick);
  CHECK(b.imu.state==HEADING_TRACKING && b.imu.bias_raw[2]==30 && b.imu.count==0);
  s.gyro[2]=30;
  for (unsigned i=0;i<20;++i) { tick+=20; north_imu(&b,&s,tick); north_mag(&b,&m,tick); }
  CHECK(north_state(&b,tick)==NORTH_TRACKING);
  /* A and B see the same gyro: only B receives magnetic corrections. */
  north_t a=b; north_manual_reference(&a); north_imu(&a,&s,tick);
  s.gyro[2]=87; /* Deliberate ~1 dps residual bias, not a hardware measurement. */
  for (unsigned i=0;i<600;++i) {
    tick+=20;
    north_imu(&a,&s,tick); north_imu(&b,&s,tick); north_mag(&b,&m,tick);
  }
  CHECK(fabsf(remainderf(a.fused,360)+11.97f)<.1f);
  CHECK(fabsf(remainderf(b.fused,360))<5.2f);
  CHECK(!a.mag_used && north_state(&a,tick)==NORTH_TRACKING);
  /* Known 45-degree roll: tilt-compensated north remains zero. */
  north_init(&b,&cal);
  b.imu.state=HEADING_TRACKING; b.imu.timed=b.imu.direction_valid=true;
  b.imu.tick=tick; b.imu.q[0]=.92387953f; b.imu.q[1]=.38268343f;
  b.accel[1]=b.accel[2]=.70710678f;
  m.xyz[0]=-1061; m.xyz[1]=1125; m.xyz[2]=1061;
  north_mag(&b,&m,tick);
  CHECK(b.compass_valid && fabsf(remainderf(b.compass,360))<.1f);
  /* Turning about world vertical while rolled needs both Y and Z gyro. */
  heading_t h=b.imu; h.bias_valid=true;
  imu_sample_t tilted={.accel={-11592,0,11592},.gyro={-808,0,808}};
  float gravity[3]={-.70710678f,0,.70710678f};
  for (unsigned i=0;i<50;++i) { tick+=20; heading_update(&h,&tilted,tick,gravity); }
  CHECK(h.direction_valid && fabsf(h.yaw_deg-20)<.1f);
  /* New boot loses bias; ordinary re-reference did not. */
  north_init(&b,&cal); north_reference(&b); CHECK(!b.imu.bias_valid);

  gnss_t g={0}; navigator_t n; navigator_init(&n,0);
  navigator_press(&n,&g,0);
  for (unsigned i=0;i<10;++i) { fix(&g,i,i*1000); navigator_update(&n,&g,0,false,i*1000); }
  CHECK(g.fixes==10 && g.bad==0 && n.home_valid && n.state==NAV_SLEEP_NOTICE);
  int32_t home_lat=n.home_lat,home_lon=n.home_lon;
  navigator_update(&n,&g,0,false,12001); CHECK(n.state==NAV_SLEEP);
  navigator_press(&n,&g,13000);
  for (unsigned i=13;i<17;++i) { fix(&g,i,i*1000); navigator_update(&n,&g,0,false,i*1000); }
  CHECK(n.arrived && !strcmp(navigator_status(&n),"ARRIVED"));
  g.lat_e7-=9000; ++g.fixes; g.utc_ms+=1000; g.updated=17000;
  navigator_update(&n,&g,90,false,17000);
  CHECK(n.distance>99 && n.distance<102 && !n.arrived);
  CHECK(n.sector==2 && n.home_lat==home_lat && n.home_lon==home_lon);
  matrix_frame_t frame=navigator_display(&n,17000),expected=matrix_pointer(2);
  CHECK(frame.red==expected.red && frame.green==expected.green);
  navigator_update(&n,&g,90,false,20001); CHECK(!strcmp(navigator_status(&n),"NO_FIX"));
  float distance,bearing;
  CHECK(navigator_geometry(473800000,85400000,473809000,85400000,&distance,&bearing));
  CHECK(fabsf(distance-100.075f)<.02f && fabsf(bearing)<.01f);
  return 0;
}
