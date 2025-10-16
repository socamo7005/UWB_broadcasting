#include "particle_oriented.h"
#include "trigonometry.h"
#include "randomgenerator.h"
#include "draw.h"
using namespace std;
static constexpr float MIN_SPEED = 1.5f; // m/s

particle_oriented::particle_oriented(int i, vector<float> s, float tstep)
{
  state = s;
  ID = i;
  dt = tstep;
  orientation = state[STATE_YAW];
  controller->set_saturation_v(0.5);
  controller->set_saturation_dpsi(0.3); // 180 deg/s
  controller->init(ID);
  manual = false;
}

vector<float> particle_oriented::state_update(vector<float> s)
{
  // NED frame
  // x+ towards North
  // y+ towards East
  float vx_des, vy_des, des_dsprate = 0.;
  float vx_global, vy_global, dpsirate;

  if (!manual)
  {
    controller->get_velocity_command(ID, vx_des, vy_des);
  }
  else
  {
    vx_des = manualx;
    vy_des = manualy;
    dpsirate = manualpsi_delta;
  }
//  controller->saturate_v(vx_des);
//  controller->saturate_v(vy_des);
#if COMMAND_LOCAL
  rotate_l2g_xy(vx_des, vy_des, s[STATE_YAW], vx_global, vy_global);
#else
  vx_global = vx_des;
  vy_global = vy_des;
#endif
  // Heading
  des_dsprate = atan2(vy_global, vx_global); 
  float angle_diff = wrapToPi_f(des_dsprate - orientation);
  dpsirate = angle_diff / dt;
  controller->saturate_dpsi(dpsirate);
  s.at(STATE_YAWRATE) = dpsirate;
  s.at(STATE_YAW) += s[STATE_YAWRATE] * dt;
  orientation = wrapToPi_f(s[STATE_YAW]);

  // Calculate general velocity
  float velocity = sqrt(vx_global * vx_global + vy_global * vy_global);

  // Ensure velocity is not below the minimum threshold
  if (velocity < MIN_SPEED)
  {
    float scale = MIN_SPEED / velocity;
    vx_global *= scale;
    vy_global *= scale;
  }
  // Saturate the velocity if it exceeds the maximum allowed speed
  controller->saturate_v(vx_global);
  controller->saturate_v(vy_global);
  // Update global vx and vy to go in the direction of the orientation
  vx_global = cos(orientation) * sqrt(vx_global * vx_global + vy_global * vy_global);
  vy_global = sin(orientation) * sqrt(vx_global * vx_global + vy_global * vy_global);

  // Acceleration control
  float ka = 2;
  s.at(STATE_AX) = ka * (vx_global - s[STATE_VX]); // Acceleration global frame
  s.at(STATE_AY) = ka * (vy_global - s[STATE_VY]); // Acceleration global frame
  moving = controller->moving;

  // Velocity
  s.at(STATE_VX) += s[STATE_AX] * dt; // Velocity x global frame
  s.at(STATE_VY) += s[STATE_AY] * dt; // Velocity y global frame

  // Position
  s.at(STATE_X) += s[STATE_VX] * dt + 0.5 * s[STATE_AX] * pow(dt, 2); // Position x global frame
  s.at(STATE_Y) += s[STATE_VY] * dt + 0.5 * s[STATE_AY] * pow(dt, 2); // Position y global frame

  return s;
};

void particle_oriented::animation()
{
  draw d;

  d.triangle(param->scale());
}
