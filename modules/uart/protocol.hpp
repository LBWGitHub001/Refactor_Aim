#ifndef IO__GIMBAL_PROTOCOL_HPP
#define IO__GIMBAL_PROTOCOL_HPP

#include <cstdint>

#include <Eigen/Geometry>

namespace io
{

struct __attribute__((packed)) FrameHead
{
  uint8_t header = 0xFF;
  uint8_t length = 0;
  uint8_t id = 0;
};

struct __attribute__((packed)) FrameTail
{
  uint8_t crc8 = 0x0d;
};

enum Recv_ID
{
  GimbalMsg = 0x14,
  ChassisMsg = 0x86,
};

enum Send_ID
{
  GimbalCmd = 0x81,
};

struct __attribute__((packed)) GimbalToVision
{
  uint8_t mode;
  float roll;
  float pitch;
  float yaw;
};

struct __attribute__((packed)) ChassisToVision
{
  float acc_x;
  float acc_y;
  float acc_z;
};

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t success;
  float pitch;
  float yaw;
  float distance;
  float w_pitch;
  float w_yaw;
  float jmp_time;
  uint8_t target_rate;
  uint8_t target_number;
};

static_assert(sizeof(GimbalToVision) == 13);
static_assert(sizeof(VisionToGimbal) == 27);
static_assert(sizeof(ChassisToVision) == 12);

enum class GimbalMode
{
  IDLE,
  AUTO_AIM,
  SMALL_BUFF,
  BIG_BUFF
};

struct GimbalState
{
  float yaw = 0;
  float yaw_vel = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float bullet_speed = 0;
  uint16_t bullet_count = 0;
  Eigen::Quaterniond q{1, 0, 0, 0};
};

/// 底盘加速度，云台系。
struct ChassisState
{
  float acc_x = 0;
  float acc_y = 0;
  float acc_z = 0;
};

}  // namespace io

#endif  // IO__GIMBAL_PROTOCOL_HPP
