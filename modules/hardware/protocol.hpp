#ifndef IO__GIMBAL_PROTOCOL_HPP
#define IO__GIMBAL_PROTOCOL_HPP

#include <cstdint>
#include <Eigen/Geometry>

namespace io
{

// 帧头：header(0xFF) + length(总帧长) + id
struct __attribute__((packed)) FrameHead
{
  uint8_t header = 0xFF;
  uint8_t length = 0;
  uint8_t id = 0;
};

// 帧尾：CRC8（固定值 0x0D，与下位机约定）
struct __attribute__((packed)) FrameTail
{
  uint8_t crc8 = 0x0d;
};

enum Recv_ID
{
  GimbalMsg = 0x14,
  ChassisMsg = 0x86,     // 兼容旧固件
  ChassisAccMsg = 0x87,  // 底盘三轴加速度补偿量
  ReferenceMsg = 0x2F,
};

enum Send_ID
{
  GimbalCmd = 0x81,
};

// 上行帧 payload：云台 → 视觉，ID = 0x14，共 25 字节
struct __attribute__((packed)) GimbalToVision
{
  uint8_t mode;  // 0:空闲 1:自瞄 2:小符 3:大符
  float roll;    // 度
  float pitch;   // 度
  float yaw;     // 度
};

// 0x87 与旧版 0x86 共用 12 字节载荷。云台系，已去重力并取负，单位 m/s²。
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

// 下行帧 payload：视觉 → 云台，ID = 0x81，共 27 字节
struct __attribute__((packed)) VisionToGimbal
{
  uint8_t success;      // 0:不控制 1:控制不开火 2:控制+开火
  float pitch;          // 度
  float yaw;            // 度
  float distance;       // m
  float w_pitch;        // 度/s
  float w_yaw;          // 度/s
  float jmp_time;       // s
  uint8_t target_rate;
  uint8_t target_number;
};

static_assert(sizeof(GimbalToVision) == 13);
static_assert(sizeof(VisionToGimbal) == 27);
static_assert(sizeof(ChassisToVision) == 12);
static_assert(sizeof(ReferenceToVision) == 1);

enum class GimbalMode
{
  IDLE,
  AUTO_AIM,
  SMALL_BUFF,
  BIG_BUFF
};

struct GimbalState
{
  float yaw;             // rad（由度转换）
  float yaw_vel;         // rad/s（新协议不提供，恒为 0）
  float pitch;           // rad（由度转换）
  float pitch_vel;       // rad/s（新协议不提供，恒为 0）
  float bullet_speed;    // m/s（新协议不提供，恒为 0）
  uint16_t bullet_count; // 新协议不提供，恒为 0

  Eigen::Quaterniond q;
};

struct ChassisState //在云台系中
{
  float acc_x;
  float acc_y;
  float acc_z;
};

struct ReferenceState //裁判系统 & 操作手信息
{
  bool right_down;
};


}  // namespace io

#endif  // IO__GIMBAL_PROTOCOL_HPP
