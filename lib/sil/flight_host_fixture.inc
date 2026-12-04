/* Host device and scheduler fixture adapted from Flight fe5eaedf tests/simulation/sil_flight.c. */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "board.h"
#include "board_identity.h"
#include "systime.h"
#include "adis16505.h"
#include "dshot.h"
#include "unicore_ascii/unicore_ascii.h"
#include "mavlink/mavlink_frame.h"
#include "sim/fmt_sim_host.h"
#include "ins_model.h"
/* Execute one real owner turn at a time on a deterministic Host scheduler.
 * No Port is mocked. Only the RTOS/board/time boundary is replaced. */
#include "applications/runtime/runtime_data.c"
#include "applications/runtime/runtime_data_snapshot.c"
#include "applications/runtime/runtime.c"
#include "applications/tasks/task_manager.c"
#include "applications/tasks/sensor/task_sensor.c"
#include "applications/tasks/mission/task_mission.c"
#include "applications/tasks/mpc/task_mpc.c"
#include "applications/tasks/actuator/task_actuator.c"
#include "applications/tasks/communication/task_comm.c"
#include "applications/tasks/communication/task_rc.c"
#include "applications/tasks/communication/task_radio.c"
#include "applications/tasks/communication/task_gcs.c"
#include "applications/tasks/supervisor/task_supervisor.c"
#include "middleware/communication/telemetry_link/telemetry_link.c"
static ClockInstant test_clock={0x12345678,1000000,1,0};
static struct imu_raw_sample test_imu;
static int test_imu_pending;
static unsigned checks,failures,sem_calls,commits,inhibits;
static struct dshot_stats sil_dshot_stats;
static int imu_token, dshot_token, timebase_token, gnss_token_dev, rc_token_dev, radio_token_dev, wdt_token;
static jmp_buf scheduler;
static bool owner_turn_active, plan_pending, mpc_pending;
enum {
  SIL_HEARTBEAT_SLOT = FCU_SENSOR_METRICS_ID - FCU_OPERATION_STATUS_ID + 1u,
  SIL_PACKET_COUNT = SIL_HEARTBEAT_SLOT + 1u,
};
static unsigned gnss_log_requests;
static uint64_t last_fmt_us;
static int fmt_online;
static mavlink_fmt_state_t fmt_state, fmt_origin;

void flight_sil_configure_controller(ProductControllerConfig *controller)
{
  if (!fmt_online)
    return;

  /* FLIGHT-26: use the rate-loop damping measured against the FMT X-frame
   * dynamics. This fixture runs with the UDP plant and SIM_CONTROLLED_STOP. */
  for (unsigned axis = 0; axis < 3; ++axis) {
    controller->payload.rate_kp_nm_per_radps[axis] = 0.30f;
    controller->payload.rate_kd_nm_per_radps2[axis] = 0.004f;
  }
  printf("[fmt] rate gains kp=0.30 kd=0.004 on all axes\n");
}

static rt_err_t (*test_tx_complete)(rt_device_t,void *);
#define CHECK(x) do { ++checks; if(!(x)) { ++failures; printf("FAIL %u: %s\n",__LINE__,#x); } } while(0)
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { (void)level; }
rt_base_t rt_enter_critical(void) { return 0; }
void rt_exit_critical(void) {}
int rt_mutex_init(struct rt_mutex *m,const char *s,int f) { (void)m;(void)s;(void)f;return 0; }
int rt_mutex_detach(struct rt_mutex *m) { (void)m;return 0; }
int rt_mutex_take(struct rt_mutex *m,rt_int32_t w) { (void)m;(void)w;return 0; }
int rt_mutex_release(struct rt_mutex *m) { (void)m;return 0; }
int rt_sem_init(struct rt_semaphore *s,const char *n,int v,int f) { (void)s;(void)n;(void)v;(void)f;return 0; }
int rt_sem_detach(struct rt_semaphore *s) { (void)s;return 0; }
int rt_sem_release(struct rt_semaphore *s)
{
    if (s == &runtime_data.plan_event)
        plan_pending = true;
    if (s == &runtime_data.mpc_event)
        mpc_pending = true;
    return RT_EOK;
}
int rt_sem_take(struct rt_semaphore *s, rt_tick_t timeout)
{
    (void)timeout;
    if (s == &g_cleanup_sem) {
        /* There are no background threads in a Simulink invocation. */
        for (unsigned i = 0; i < TASK_COUNT; ++i) {
            if (g_thread_state[i].started)
                task_thread_cleanup(&g_threads[i]);
        }
        return RT_EOK;
    }
    if (owner_turn_active && sem_calls++)
        longjmp(scheduler, 1);
    return RT_EOK;
}
rt_tick_t rt_tick_get(void) { return (rt_tick_t)(test_clock.monotonic_us/1000); }
rt_tick_t rt_tick_from_millisecond(unsigned ms) { return ms; }
void rt_thread_delay_until(rt_tick_t *l,rt_tick_t t) { (void)l;(void)t;if (owner_turn_active) longjmp(scheduler,1); }
rt_err_t rt_thread_mdelay(rt_int32_t ms) { (void)ms;if (owner_turn_active) longjmp(scheduler,1);return RT_EOK; }
int rt_thread_init(struct rt_thread *t,const char *n,void (*e)(void *),void *p,void *s,unsigned z,rt_uint8_t pri,unsigned tick) {
  (void)t;(void)n;(void)e;(void)p;(void)s;(void)z;(void)pri;(void)tick;return 0;
}
int rt_thread_startup(struct rt_thread *t) { (void)t;return 0; }
int rt_thread_detach(struct rt_thread *t) { if (t->cleanup) t->cleanup(t); return RT_EOK; }
rt_device_t rt_device_find(const char *name) {
  if(!strcmp(name,"imu")) return (rt_device_t)&imu_token;
  if(!strcmp(name,"dshot")) return (rt_device_t)&dshot_token;
  if(!strcmp(name,"timebase")) return (rt_device_t)&timebase_token;
  if(!strcmp(name,"uart4")) return (rt_device_t)&gnss_token_dev;
  if(!strcmp(name,"uart3")) return (rt_device_t)&rc_token_dev;
  if(!strcmp(name,"uart2")) return (rt_device_t)&radio_token_dev;
  if(!strcmp(name,"wdt")) return (rt_device_t)&wdt_token;
  return 0;
}
rt_err_t rt_device_open(rt_device_t d,rt_uint16_t f) {
  if(d==(rt_device_t)&radio_token_dev)
    CHECK(f==(RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING | RT_SERIAL_TX_NON_BLOCKING));
  if(d==(rt_device_t)&gnss_token_dev || d==(rt_device_t)&rc_token_dev)
    CHECK(f==(RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING | RT_SERIAL_TX_BLOCKING));
  return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t d) { (void)d;return RT_EOK; }
rt_err_t rt_device_control(rt_device_t d,int c,void *p) {
  if(d==(rt_device_t)&dshot_token) {
    if(c==DSHOT_CTRL_GET_STATS && p) *(struct dshot_stats *)p=sil_dshot_stats;
    if(c==DSHOT_CTRL_STOP) {
      ++inhibits;
      sil_dshot_stats.active=0u;
      sil_dshot_stats.pending=0u;
    }
    return RT_EOK;
  }
  if(c==RT_SERIAL_CTRL_GET_CONFIG) ((struct serial_configure *)p)->baud_rate=115200u;
  if(d==(rt_device_t)&gnss_token_dev && c==RT_DEVICE_CTRL_CONFIG)
    CHECK(((const struct serial_configure *)p)->baud_rate==460800u);
  return RT_EOK;
}
rt_err_t rt_device_set_rx_indicate(rt_device_t d,rt_err_t (*cb)(rt_device_t,rt_size_t)) {
  (void)d;(void)cb;return RT_EOK;
}
uint64_t board_boot_id(void) { return test_clock.boot_id; }
rt_err_t rt_device_set_tx_complete(rt_device_t d,rt_err_t (*callback)(rt_device_t,void *)) {
  (void)d;test_tx_complete=callback;return RT_EOK;
}
rt_ssize_t rt_device_read(rt_device_t d,int pos,void *data,size_t length) {
  (void)pos;
  if(d==(rt_device_t)&imu_token) {
    if(!test_imu_pending || length<sizeof(test_imu)) return 0;
    memcpy(data,&test_imu,sizeof(test_imu));test_imu_pending=0;
    return (rt_ssize_t)sizeof(test_imu);
  }
  (void)data;(void)length;return 0;
}
rt_ssize_t rt_device_write(rt_device_t d,int pos,const void *data,size_t length) {
  const uint8_t *p=(const uint8_t *)data;unsigned id,slot;
  (void)pos;
  if(d==(rt_device_t)&gnss_token_dev) {
    /* See tests/runtime/test_runtime.c: assert the request shape, not a
     * hard-coded receiver port token. */
    char command[64];
    CHECK(length>0 && length<sizeof(command));
    if (length>0 && length<sizeof(command)) {
      memcpy(command,data,length); command[length]='\0';
      CHECK(!strncmp(command,"BESTNAVA ",9));
      CHECK(strstr(command," 0.1\r\nRECTIMEA ")!=NULL);
      CHECK(length>1 && command[length-2]=='\r' && command[length-1]=='\n');
    }
    gnss_log_requests++;
  }
  if(d==(rt_device_t)&rc_token_dev) {
    static const uint8_t bind[] = {0xc8, 7, 0x32, 0xec, 0xc8, 0x10, 1, 0x9e, 0xe8};
    CHECK(length == sizeof(bind) && memcmp(data, bind, sizeof(bind)) == 0);
    return length == sizeof(bind) && memcmp(data, bind, sizeof(bind)) == 0 ? (rt_ssize_t)length : 0;
  }
  if(d==(rt_device_t)&dshot_token) {
    if(length==8) {
      ++commits;
      sil_dshot_stats.frames++;
      sil_dshot_stats.completed_frames=sil_dshot_stats.frames;
      sil_dshot_stats.active=0u;
      sil_dshot_stats.pending=0u;
    }
    return (rt_ssize_t)length;
  }
  if(d==(rt_device_t)&radio_token_dev) {
    CHECK(length>=12 && p[0]==0xfd);CHECK(p==tx_frame && length<=sizeof(tx_frame));
    id=p[7]|((unsigned)p[8]<<8)|((unsigned)p[9]<<16);
    slot = id == 0 ? SIL_HEARTBEAT_SLOT :
        id >= FCU_OPERATION_STATUS_ID && id <= FCU_SENSOR_METRICS_ID ?
            id - FCU_OPERATION_STATUS_ID : SIL_PACKET_COUNT;
    CHECK(slot<SIL_PACKET_COUNT || id==1 || id==PARAM_VALUE || id==24 || id==31 || id==32 ||
          id==74 /* VFR_HUD */ || id==MAVLINK_ALTITUDE_ID ||
          id==EXTENDED_SYS_STATE || id==253 /* STATUSTEXT */ || id==65 /* RC_CHANNELS */);
    if(test_tx_complete) test_tx_complete(d,RT_NULL);
  }
  return (rt_ssize_t)length;
}
int rt_interrupt_get_nest(void) { return 0; }
rt_thread_t rt_thread_self(void) { return RT_NULL; }

static void turn(void (*owner)(void *))
{
    sem_calls = 0;
    owner_turn_active = true;
    if (!setjmp(scheduler))
        owner(NULL);
    owner_turn_active = false;
}
static ContractHeader h(unsigned source,uint64_t expiry) {
  ContractHeader header;local_header(&header,source,0,test_clock.monotonic_us);
  header.valid_until_us=expiry;header.sequence=1;return header;
}
static void feed_gnss(unsigned sequence) {
  SensorMeasurement m; unsigned axis;
  memset(&m,0,sizeof(m));m.header=h(SOURCE_GNSS,test_clock.monotonic_us+20000);
  m.header.frame_id=FRAME_WGS84_GEODETIC;m.header.sequence=sequence;
  m.measurement_kind=PRODUCT_MEASUREMENT_GNSS;m.sensor_instance_id=4;
  m.payload.gnss.header=m.header;m.payload.gnss.sensor_instance_id=4;
  m.payload.gnss.calibration_version=1;m.payload.gnss.quality_flags=15;
  m.payload.gnss.fix_type=GNSS_FIX_RTK_FIXED;
  /* The HIL/synthetic receiver in this scenario simulates a 16-satellite
   * multi-GNSS fix. The receiver protocol carries only a total count, so the
   * SIL fixture declares the per-constellation split explicitly instead of
   * letting the firmware invent one. */
  m.payload.gnss.satellite_count=16u;
  m.payload.gnss.latitude_deg=0.0;m.payload.gnss.longitude_deg=0.0;m.payload.gnss.altitude_m=0;
  if (fmt_online) {
    /* Position and velocity use the same local plant frame. Invert the WGS84
     * local mapping at the fixture's equatorial origin. */
    const double radians_to_degrees = 57.29577951308232;
    const double meridian_radius_m = 6335439.32729282;
    const double prime_vertical_radius_m = 6378137.0;
    m.payload.gnss.latitude_deg = ((double)fmt_state.position_ned_m[0] - fmt_origin.position_ned_m[0]) *
                                  radians_to_degrees / meridian_radius_m;
    m.payload.gnss.longitude_deg = ((double)fmt_state.position_ned_m[1] - fmt_origin.position_ned_m[1]) *
                                   radians_to_degrees / prime_vertical_radius_m;
    m.payload.gnss.altitude_m = fmt_origin.position_ned_m[2] - fmt_state.position_ned_m[2];
    memcpy(m.payload.gnss.velocity_ned_mps, fmt_state.velocity_ned_mps,
           sizeof(fmt_state.velocity_ned_mps));
  }
  for(axis=0;axis<3;++axis) {
    m.payload.gnss.position_variance_m2[axis]=.04f;
    m.payload.gnss.velocity_variance_m2ps2[axis]=.01f;
  }
  CHECK(runtime_submit_measurement(&m)==STATUS_OK);
  runtime_update_gnss_constellations(0x07u, 6u, 8u, 2u, 0u, test_clock.monotonic_us);
}

/* ======================================================================
 * SIL flight-logic scenario
 *
 * Runs the production runtime + owners (no Port is mocked) against a
 * deterministic clock and a synthesized sensor set, then submits the same
 * OperationRequest/OperatorInput that a protocol adapter would deliver. It
 * answers one question with evidence: can the composed firmware reach
 * ARM and drive the control chain?
 * ==================================================================== */

static unsigned sil_requests;
enum { SIL_MISSION_ID = 17, SIL_MISSION_TRANSACTION = 1, SIL_COMMAND_SESSION = 0x5151 };
static uint32_t sil_mission_transaction = SIL_MISSION_TRANSACTION;

static int fmt_fresh(void)
{
  return last_fmt_us != 0 && test_clock.monotonic_us - last_fmt_us < 350000u;
}

static float fmt_height(void)
{
  return fmt_origin.position_ned_m[2] - fmt_state.position_ned_m[2];
}

uint8_t flight_sil_ground_contact(void)
{
  if (!fmt_online)
    return GROUND_CONTACT_CONTACT;
  if (!fmt_fresh())
    return GROUND_CONTACT_UNKNOWN;
  return fabsf(fmt_height()) < .06f && fabsf(fmt_state.velocity_ned_mps[2]) < .2f ?
      GROUND_CONTACT_CONTACT : GROUND_CONTACT_NO_CONTACT;
}

static int current_commit(void)
{
  const ActuatorCommitReceipt *receipt = &runtime_data.receipt;
  const ActuationPermit *permit = &runtime_data.control_plan.permit;
  return receipt->result_code == ACTUATOR_RECEIPT_COMMITTED &&
         receipt->receipt_expires_at_us > test_clock.monotonic_us &&
         permit->permit_flags == PERMIT_SCOPE_CONTROL_ACTIVE &&
         permit->permit_epoch == receipt->permit_epoch &&
         permit->permit_expires_at_us > test_clock.monotonic_us;
}

static void feed_baro(unsigned sequence, float altitude_m)
{
  SensorMeasurement m;
  memset(&m, 0, sizeof(m));
  m.header = h(SOURCE_BARO, test_clock.monotonic_us + 20000);
  m.header.sequence = sequence;
  m.measurement_kind = PRODUCT_MEASUREMENT_BARO;
  m.sensor_instance_id = 3;
  m.payload.baro.header = m.header;
  m.payload.baro.sensor_instance_id = 3;
  m.payload.baro.calibration_version = 1;
  m.payload.baro.altitude_m = altitude_m;
  m.payload.baro.variance_m2 = .25f;
  m.payload.baro.quality_flags = 7;
  CHECK(runtime_submit_measurement(&m) == STATUS_OK);
}

static void feed_operator(uint16_t mode_bits, float throttle)
{
  OperatorInput in;
  memset(&in, 0, sizeof(in));
  in.header = h(SOURCE_RC, test_clock.monotonic_us + 50000);
  in.header.message_type = MSG_OPERATOR_INPUT;
  in.header.sequence = ++sil_requests;
  in.input_layout_id = PRODUCT_OPERATOR_INPUT_LAYOUT_ID;
  in.valid_axis_mask = 15;
  in.payload.throttle_norm = throttle;
  in.payload.mode_switch_bits = mode_bits;
  CHECK(runtime_submit_operator(&in) == STATUS_OK);
}

static uint32_t submit_command_with_target(uint16_t command, uint32_t prearm_epoch,
                                           float altitude_m, const float *target_ned)
{
  OperationRequest req;
  memset(&req, 0, sizeof(req));
  req.header = h(SOURCE_GCS, test_clock.monotonic_us + 200000);
  req.header.message_type = MSG_OPERATION_REQUEST;
  req.header.sequence = ++sil_requests;
  req.request_id = 1000u + sil_requests;
  req.source_session_id = SIL_COMMAND_SESSION;
  req.command_code = command;
  req.authority_class = 0;
  req.execution_deadline_us = test_clock.monotonic_us + 150000u;
  if (command == PRODUCT_CMD_ARM) {
    req.payload.valid_mask = PRODUCT_OPERATION_VALID_PREARM_EPOCH;
    req.payload.prearm_check_epoch = prearm_epoch;
  } else if (command == PRODUCT_CMD_TAKEOFF) {
    req.payload.valid_mask = PRODUCT_OPERATION_VALID_ALTITUDE_ABOVE_HOME;
    req.payload.requested_altitude_m = altitude_m;
  } else if (command == PRODUCT_CMD_SET_HOME) {
    req.payload.valid_mask = PRODUCT_OPERATION_VALID_TARGET_NED;
    memcpy(req.payload.target_ned_m, target_ned ? target_ned : runtime_data.nav.core.position_ned_m,
           sizeof(req.payload.target_ned_m));
  } else if (command == PRODUCT_CMD_MISSION_COMMIT) {
    req.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    req.payload.mission_id = SIL_MISSION_ID;
    req.payload.mission_transaction_id = sil_mission_transaction;
  } else if (command >= PRODUCT_CMD_MISSION_START && command <= PRODUCT_CMD_MISSION_CLEAR &&
             !(command == PRODUCT_CMD_MISSION_CLEAR &&
               fms_output.mission_status.mission_state == MISSION_STATE_IDLE)) {
    req.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_EPOCH;
    req.payload.mission_id = SIL_MISSION_ID;
    req.payload.mission_epoch = fms_output.mission_status.mission_epoch;
  }
  const Status status = runtime_submit_request(&req);
  if (status != STATUS_OK)
    return 0;
  return req.request_id;
}

static uint32_t submit_command(uint16_t command, uint32_t prearm_epoch, float altitude_m)
{
  return submit_command_with_target(command, prearm_epoch, altitude_m, NULL);
}
