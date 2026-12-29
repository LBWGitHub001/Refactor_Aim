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
  ChassisMsg = 0x86,  // 旧固件的底盘加速度
  ChassisAccMsg = 0x87,
  ReferenceMsg = 0x2F,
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

struct __attribute__((packed)) ReferenceToVision
{
  uint8_t right_down;
};
static_assert(sizeof(ReferenceToVision) == 1);

struct ReferenceState
{
  bool right_down = false;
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
  GimbalMode mode = GimbalMode::IDLE;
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

/// 发给云台的指令。单位是弧度和弧度每秒；加速度字段协议里没有，发送时忽略。
/// 保留 VisionToGimbal 27 字节帧结构不变，distance 下发到 distance 字段，yaw0（转度）下发到 jmp_time 字段。
struct GimbalCommand
{
  bool control = false;
  bool fire = false;
  float yaw = 0;
  float yaw_vel = 0;
  float yaw_acc = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float pitch_acc = 0;
  float distance = 0;
  float yaw0 = 0;
};

}  // namespace io

#endif  // IO__GIMBAL_PROTOCOL_HPP
