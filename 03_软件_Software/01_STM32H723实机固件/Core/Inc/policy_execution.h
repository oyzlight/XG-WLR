#ifndef POLICY_EXECUTION_H
#define POLICY_EXECUTION_H

/* NORMAL contract from the supplied deployment README / wlr_policy_step.
 * Gains remain fixed. Saturation is represented as an equivalent MIT reference
 * at the sampled feedback, not by lowering Kp/Kd or switching to torque mode.
 * This predicts torque at the sampled state; it is NOT a drive current limit.
 */
#define POLICY_NORMAL_HIP_KP 50.0f
#define POLICY_NORMAL_HIP_KD 2.0f
#define POLICY_NORMAL_HIP_EFFORT_NM 3.0f
#define POLICY_HIP_RATED_EFFORT_NM 3.0f
#define POLICY_HIP_PEAK_EFFORT_NM 7.0f
#define POLICY_NORMAL_WHEEL_KD .2f
/* Hardware ratings supplied by the user. NORMAL training uses the peak bound;
 * this does not establish an allowable duration or duty cycle for real motors. */
#define POLICY_WHEEL_RATED_EFFORT_NM 1.0f
#define POLICY_WHEEL_PEAK_EFFORT_NM 2.0f
#define POLICY_NORMAL_WHEEL_EFFORT_NM 2.0f
#define POLICY_NORMAL_WHEEL_SPEED_RAD_S (2.0f*12.5663706144f) /* 240 rpm (25.13 rad/s): headroom to brake +0.75 m/s standup */
/* Hardware execution cap set to 192 rpm (20.11 rad/s) so MIT mode retains catch torque at 100-120 rpm. */
#define POLICY_WHEEL_EXECUTION_SPEED_RAD_S POLICY_NORMAL_WHEEL_SPEED_RAD_S

typedef struct {
  float position,velocity,kp,kd,torque_ff,predicted_torque;
  unsigned int torque_saturated;
} PolicyExecutionMIT;

static float PolicyExecution_Clamp(float x,float lo,float hi)
{ return x<lo?lo:(x>hi?hi:x); }
static int PolicyExecution_Finite(float x)
{ return x>=-1000000.0f && x<=1000000.0f; }
static float PolicyExecution_HipTrackingLimit(float velocity)
{
  float speed=velocity<0?-velocity:velocity;
  /* A saturated fixed-gain reference carries the damping compensation.
   * Its valid displacement can exceed 0.1rad at speed. Keep the old floor,
   * allowing the 3Nm PD envelope plus 0.001rad encoding headroom. */
  float envelope=(POLICY_NORMAL_HIP_EFFORT_NM+POLICY_NORMAL_HIP_KD*speed)/POLICY_NORMAL_HIP_KP+.001f;
  return envelope>.1f?envelope:.1f;
}

static int PolicyExecution_HipMIT(float desired,float position,float velocity,PolicyExecutionMIT *out)
{
  float requested,limited;
  if(!out || !PolicyExecution_Finite(desired) || !PolicyExecution_Finite(position) ||
      !PolicyExecution_Finite(velocity) || desired< -12.5f || desired>12.5f ||
      position< -12.5f || position>12.5f || velocity< -30 || velocity>30)return 0;
  requested=POLICY_NORMAL_HIP_KP*(desired-position)-POLICY_NORMAL_HIP_KD*velocity;
  limited=PolicyExecution_Clamp(requested,-POLICY_NORMAL_HIP_EFFORT_NM,POLICY_NORMAL_HIP_EFFORT_NM);
  out->position=requested==limited?desired:position+(limited+POLICY_NORMAL_HIP_KD*velocity)/POLICY_NORMAL_HIP_KP;
  if(out->position< -12.5f || out->position>12.5f)return 0;
  out->velocity=0;out->kp=POLICY_NORMAL_HIP_KP;out->kd=POLICY_NORMAL_HIP_KD;out->torque_ff=0;
  out->predicted_torque=limited;out->torque_saturated=requested!=limited;return 1;
}

static int PolicyExecution_WheelMITLimitedKd(float desired,float velocity,float kd_in,float effort_limit,PolicyExecutionMIT *out)
{
  float requested,limited,kd;
  if(!out || !PolicyExecution_Finite(desired) || !PolicyExecution_Finite(velocity) ||
      !PolicyExecution_Finite(kd_in) || !(kd_in>=0.10f && kd_in<=1.00f) ||
      !(effort_limit>0 && effort_limit<=POLICY_WHEEL_PEAK_EFFORT_NM) ||
      desired< -POLICY_NORMAL_WHEEL_SPEED_RAD_S-.0001f || desired>POLICY_NORMAL_WHEEL_SPEED_RAD_S+.0001f ||
      velocity< -45 || velocity>45)return 0;
  kd=kd_in;
  desired=PolicyExecution_Clamp(desired,-POLICY_NORMAL_WHEEL_SPEED_RAD_S,POLICY_NORMAL_WHEEL_SPEED_RAD_S);
  requested=kd*(desired-velocity);
  limited=PolicyExecution_Clamp(requested,-effort_limit,effort_limit);
  out->velocity=requested==limited?desired:velocity+limited/kd;
  if(out->velocity< -45 || out->velocity>45)return 0;
  out->position=0;out->kp=0;out->kd=kd;out->torque_ff=0;
  out->predicted_torque=limited;out->torque_saturated=requested!=limited;return 1;
}
static int PolicyExecution_WheelMITLimited(float desired,float velocity,float effort_limit,PolicyExecutionMIT *out)
{return PolicyExecution_WheelMITLimitedKd(desired,velocity,POLICY_NORMAL_WHEEL_KD,effort_limit,out);}
static int PolicyExecution_WheelMIT(float desired,float velocity,PolicyExecutionMIT *out)
{return PolicyExecution_WheelMITLimited(desired,velocity,POLICY_NORMAL_WHEEL_EFFORT_NM,out);}
#endif
