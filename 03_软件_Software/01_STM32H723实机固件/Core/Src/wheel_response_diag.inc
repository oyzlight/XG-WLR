/* Included by freertos.c: no blocking calls, no inference, fixed hip hold. */
volatile uint32_t wheel_response_request,wheel_response_state,wheel_response_error;
volatile uint32_t wheel_response_count,wheel_response_frozen,wheel_response_since_ms;
volatile const uint32_t wheel_response_capacity=4096U;
static uint32_t wr_phase_ms,wr_disable_ms,wr_enable_rx[2];
static uint8_t WheelResponseOwnsWheels(void) {
  return wheel_response_state>=1U && wheel_response_state<=4U;
}
static void WheelResponseStop(uint32_t error,uint32_t now) {
  wheel_response_error=error;wheel_response_state=4U;wr_phase_ms=now;
  wr_disable_ms=now-20U;
  if(error)policy_zero_pose_abort=1U;
}
static void StepWheelResponse500(void) {
  static const uint8_t ids[2]={MOTOR_LEFT_WHEEL,MOTOR_RIGHT_WHEEL};
  static PolicyFrameInput imu;
  DM_MotorState s[2];PolicyExecutionMIT mit;
  uint32_t now=HAL_GetTick(),j,elapsed,local,side,age=0;
  float desired[2]={0,0},sent[2]={0,0};
  uint8_t all_enabled=1,all_disabled=1,quiet=1;
  if(wheel_response_request==1U) {
    wheel_response_request=0U;
    if(WheelResponseOwnsWheels())return;
    if(policy_inference_enabled || PolicySixOwnsWheels() || zero500.phase!=3U ||
        policy_zero_pose_state!=5U || policy_zero_pose_error) {
      wheel_response_state=255U;wheel_response_error=1U;return;
    }
    for(j=0;j<4U;j++)if(zero500.offset[j]!=0) {
      wheel_response_state=255U;wheel_response_error=1U;return;
    }
    for(j=0;j<2U;j++) {
      if(DM_MotorGetState(ids[j],&s[j])!=HAL_OK || !s[j].valid || s[j].error!=0U ||
          now-s[j].last_rx_ms>30U || !(s[j].velocity_rad_s<.1f && s[j].velocity_rad_s>-.1f)) {
        wheel_response_state=255U;wheel_response_error=2U;return;
      }
      wr_enable_rx[j]=s[j].rx_count;
    }
    policy_fall_armed=0U;wheel_response_count=0U;wheel_response_frozen=0U;
    wheel_response_error=0U;wheel_response_state=1U;wr_phase_ms=now;
    for(j=0;j<2U;j++)if(DM_MotorEnable(ids[j])!=HAL_OK)WheelResponseStop(3U,now);
  }
  if(!WheelResponseOwnsWheels())return;
  if(wheel_response_request==2U) {wheel_response_request=0U;WheelResponseStop(9U,now);}
  if(wheel_response_state!=4U && (policy_inference_enabled || policy_zero_pose_abort ||
      zero500.phase!=3U || policy_zero_pose_state!=5U || policy_zero_pose_error))WheelResponseStop(4U,now);
  if(wheel_response_state!=4U && (PolicyObservation_ReadIMU(&imu)!=HAL_OK ||
      !(imu.gravity[2]<-.9659258f && imu.angular_rad_s[0]<3 && imu.angular_rad_s[0]>-3 &&
        imu.angular_rad_s[1]<6 && imu.angular_rad_s[1]>-6)))WheelResponseStop(5U,now);
  for(j=0;j<2U;j++) {
    if(DM_MotorGetState(ids[j],&s[j])!=HAL_OK || !s[j].valid || now-s[j].last_rx_ms>30U ||
        s[j].error>1U || !(s[j].velocity_rad_s<4 && s[j].velocity_rad_s>-4 &&
        s[j].torque_nm<1 && s[j].torque_nm>-1)) {
      if(wheel_response_state!=4U)WheelResponseStop(6U,now);
      memset(&s[j],0,sizeof(s[j]));all_disabled=0;
    }
    if(s[j].error!=1U || s[j].rx_count==wr_enable_rx[j])all_enabled=0;
    if(s[j].error!=0U || !s[j].valid || (int32_t)(s[j].last_rx_ms-wr_phase_ms)<0)all_disabled=0;
    if(!(s[j].velocity_rad_s<.15f && s[j].velocity_rad_s>-.15f))quiet=0;
    if(now-s[j].last_rx_ms>age)age=now-s[j].last_rx_ms;
  }
  if(wheel_response_state==4U) {
    if(now-wr_disable_ms>=20U) {wr_disable_ms=now;for(j=0;j<2U;j++)(void)DM_MotorDisable(ids[j]);}
    for(j=0;j<2U;j++)(void)DM_MotorSendMIT(ids[j],0,0,0,0,0);
    if(!wheel_response_frozen) {
      SCB_CleanDCache_by_Addr((uint32_t *)policy_fall_trace,sizeof(policy_fall_trace));
      __DMB();wheel_response_frozen=1U;
    }
    if(all_disabled)wheel_response_state=wheel_response_error?255U:100U;
    return; /* Keep owning/retrying until fresh disabled acknowledgements. */
  }
  if(wheel_response_state==1U) {
    for(j=0;j<2U;j++)if(DM_MotorSendMIT(ids[j],0,0,0,0,0)!=HAL_OK)WheelResponseStop(7U,now);
    if(wheel_response_state==1U && all_enabled) {
      wheel_response_state=2U;wheel_response_since_ms=now;
    } else if(wheel_response_state==1U && now-wr_phase_ms>=500U)WheelResponseStop(3U,now);
    return;
  }
  elapsed=now-wheel_response_since_ms;side=elapsed/3600U;local=elapsed%3600U;
  if(wheel_response_state==2U && elapsed>=7200U) {wheel_response_state=3U;wr_phase_ms=now;}
  if(wheel_response_state==2U) {
    /* 0 .3s, +2 .6s, 0 .4s, -2 .6s, +2 .6s, -2 .6s, 0 .5s. */
    desired[side]=local<300U?0:(local<900U?2:(local<1300U?0:(local<1900U?-2:(local<2500U?2:(local<3100U?-2:0)))));
  }
  for(j=0;j<2U;j++) {
    if(s[j].error!=1U || !PolicyExecution_WheelMITLimited(desired[j],s[j].velocity_rad_s,1.0f,&mit) ||
        DM_MotorSendMIT(ids[j],0,mit.velocity,0,mit.kd,0)!=HAL_OK) {WheelResponseStop(7U,now);return;}
    sent[j]=mit.velocity;
  }
  if(wheel_response_count<wheel_response_capacity) {
    volatile float *row=&policy_fall_trace[0][0]+12U*wheel_response_count;
    row[0]=(float)elapsed;row[1]=(float)side;row[2]=sent[0];row[3]=sent[1];
    row[4]=s[0].velocity_rad_s;row[5]=s[1].velocity_rad_s;
    row[6]=s[0].torque_nm;row[7]=s[1].torque_nm;row[8]=imu.angular_rad_s[1];
    row[9]=imu.gravity[2];row[10]=(float)wheel_response_state;row[11]=(float)age;
    wheel_response_count++;
  } else {WheelResponseStop(8U,now);return;}
  if(wheel_response_state==3U && quiet)WheelResponseStop(0U,now);
  else if(wheel_response_state==3U && now-wr_phase_ms>=500U)WheelResponseStop(8U,now);
}
