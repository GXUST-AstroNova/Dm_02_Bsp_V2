#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace referee {

/** 裁判系统裁判帧起始字节（SOF，固定 0xA5）。 */
inline constexpr std::uint8_t kSof = 0xA5U;
/** 单帧 data 段最大长度，对应 0x0310 的 300 字节。 */
inline constexpr std::size_t kMaxDataLength = 300U;
/** 裁判帧最大总长度：5B 帧头 + 2B cmd_id + 300B data + 2B CRC16。 */
inline constexpr std::size_t kMaxFrameLength = 5U + 2U + kMaxDataLength + 2U;
/** 0x0301 交互数据的固定头长度：子内容 ID(2) + 发送者 ID(2) + 接收者 ID(2)。 */
inline constexpr std::size_t kInteractionHeaderLength = 6U;
/** 0x0301 交互数据内容段最大长度（字节）。 */
inline constexpr std::size_t kMaxInteractionPayload = 112U;
/** 0x0301 交互数据 data 段最大长度：6B 头 + 112B 内容 = 118B。 */
inline constexpr std::size_t kMaxInteractionDataLength =
    kInteractionHeaderLength + kMaxInteractionPayload;
/** 兼容旧名称：等于 kMaxInteractionDataLength（118B）。 */
inline constexpr std::size_t kInteractionDataLength = kMaxInteractionDataLength;
/** 图传 0x0311 自定义指令的数据段固定长度（60 字节）。 */
inline constexpr std::size_t kVideoCommandLength = 60U;
/** VT03/VT13 图传链路键鼠遥控帧固定长度（21 字节）。 */
inline constexpr std::size_t kRemoteFrameLength = 21U;
/** VT03/VT13 图传遥控帧第 1 字节帧头（0xA9）。 */
inline constexpr std::uint8_t kRemoteSof0 = 0xA9U;
/** VT03/VT13 图传遥控帧第 2 字节帧头（0x53）。 */
inline constexpr std::uint8_t kRemoteSof1 = 0x53U;
/** 机器人可解码的命令码总数：21 个常规接收命令 + 图传 0x0311。 */
inline constexpr std::size_t kKnownCommandCount = 22U;

/** 裁判系统串口链路模式；决定波特率、可接收命令集和是否解析 21B 遥控帧。 */
enum class LinkMode : std::uint8_t {
    Standard,  ///< 常规链路：115200 8N1，底盘板 UART8；接收标准比赛数据。
    Video,     ///< 图传链路：921600 8N1，云台板 UART9；接收 0x0311 与 21B 键鼠遥控帧。
};

/** 一帧通过 CRC 校验的裁判帧只读视图；data 指向解析器内部缓冲，仅在回调内有效。 */
struct FrameView {
    std::uint8_t sequence{};        ///< 帧头 seq 包序号（0~255，原样保留）。
    std::uint16_t command{};        ///< 命令码 cmd_id（小端）。
    std::span<const std::uint8_t> data{};  ///< data 段原始字节（长度 = 帧头 data_length，不含 cmd_id/CRC）。
};

struct RemoteControlState;

/** FrameParser 的解析统计；Standard/Video 共用，Video 额外统计 21B 遥控帧。 */
struct ParserStats {
    std::uint32_t frames{};             ///< 通过 CRC8/CRC16 校验的裁判帧总数。
    std::uint32_t header_crc_errors{};  ///< 帧头 CRC8 校验失败次数。
    std::uint32_t frame_crc_errors{};   ///< 整帧 CRC16 校验失败次数。
    std::uint32_t length_errors{};      ///< data_length > 300 或接收缓冲溢出次数。
    std::uint32_t resync_bytes{};       ///< 重同步过程中丢弃的字节数（含前导噪声/坏帧残余）。
    std::uint32_t remote_frames{};      ///< Video 模式下通过校验的 21B 键鼠遥控帧数量。
    std::uint32_t remote_crc_errors{};  ///< Video 模式下 21B 遥控帧 CRC-16/CCITT-FALSE 失败的次数。
};

/** 裁判系统帧头 CRC8：初值 0xFF，反射多项式 0x8C；覆盖帧头前 4 字节。 */
std::uint8_t crc8(std::span<const std::uint8_t> bytes) noexcept;
/** 裁判系统整帧 CRC16：初值 0xFFFF，反射多项式 0x8408；覆盖除尾部 2B 外的整帧。 */
std::uint16_t crc16(std::span<const std::uint8_t> bytes) noexcept;

/**
 * 裁判帧 + 图传 21B 遥控帧的流式解析器。
 * - Standard：只识别 0xA5 开头的裁判帧，行为与原实现一致；
 * - Video：在同一字节流中同时识别 0xA5 裁判帧与 0xA9 0x53 起始的 21B VT 遥控帧。
 */
class FrameParser {
public:
    /** 裁判帧回调：每次解析出通过校验的 FrameView 时调用，data 仅在回调期间有效。 */
    using FrameCallback = void (*)(void*, const FrameView&) noexcept;
    /** 遥控帧回调：Video 模式下每次解析出通过 CRC 的 21B 键鼠遥控帧时调用。 */
    using RemoteCallback = void (*)(void*, const RemoteControlState&) noexcept;

    /** @param mode 链路模式；Standard 不解析 0xA9 遥控帧，Video 同时解析两类帧。 */
    explicit FrameParser(LinkMode mode = LinkMode::Standard) noexcept : mode_(mode) {}
    /**
     * 逐字节喂入串口数据并解析；可任意分片调用。
     * @param bytes 本次收到的原始字节（可包含多帧/半帧/噪声）。
     * @param context 原样传给回调的上下文指针。
     * @param callback 裁判帧回调，可为 nullptr。
     * @param remote_callback 遥控帧回调；仅 Video 模式调用，可为 nullptr（此时只统计不交付状态）。
     */
    void feed(std::span<const std::uint8_t> bytes, void* context,
              FrameCallback callback,
              RemoteCallback remote_callback = nullptr) noexcept;
    /** 清空未完成的半帧缓冲（不清空累计统计）。 */
    void reset() noexcept { used_ = 0U; }
    /** 返回累计解析统计快照。 */
    [[nodiscard]] ParserStats stats() const noexcept { return stats_; }

private:
    void consumeByte(std::uint8_t byte, void* context, FrameCallback callback,
                     RemoteCallback remote_callback) noexcept;
    void discard(std::size_t count) noexcept;

    std::array<std::uint8_t, kMaxFrameLength> buffer_{};  ///< 接收/重同步缓冲（最大 309B，可容纳 21B 遥控帧）。
    std::size_t used_{};                                  ///< buffer_ 中当前有效字节数。
    ParserStats stats_{};                                 ///< 累计解析统计。
    LinkMode mode_{LinkMode::Standard};                   ///< 当前链路模式，决定是否识别 0xA9 遥控帧。
};

/** 0x0001 比赛状态数据（常规链路，1Hz）。 */
struct GameStatus {
    std::uint8_t game_type{};        ///< 比赛类型（bit0-3）：1 超级对抗赛、2 高校单项赛、3 ICRA AI 挑战赛、4 联盟赛 3V3、5 联盟赛步兵对抗。
    std::uint8_t game_progress{};    ///< 当前比赛阶段（bit4-7）：0 未开始、1 准备、2 自检、3 五秒倒计时、4 比赛中、5 结算中。
    std::uint16_t stage_remain_time{}; ///< 当前阶段剩余时间，单位：秒。
    std::uint64_t unix_timestamp{};  ///< UNIX 时间戳（秒），机器人正确连接裁判系统 NTP 后生效。
};

/** 0x0002 比赛结果数据（比赛结束时触发）。 */
struct GameResult {
    std::uint8_t winner{};  ///< 胜者：0 平局、1 红方胜利、2 蓝方胜利。
};

/** 0x0003 机器人血量数据（常规链路，3Hz）。 */
struct GameRobotHp {
    std::uint16_t ally_1_robot_hp{};   ///< 己方 1 号重装机器人血量；未上场/被罚下为 0。
    std::uint16_t reserved{};          ///< 保留位，原样保留。
    std::uint16_t ally_3_robot_hp{};   ///< 己方 3 号步兵机器人血量。
    std::uint16_t ally_4_robot_hp{};   ///< 己方 4 号步兵机器人血量。
    std::int16_t damage_difference{};  ///< 己方全队总伤害 − 对方全队总伤害。
    std::uint16_t ally_7_robot_hp{};   ///< 己方 7 号哨兵机器人血量。
    std::uint16_t outpost_r_hp{};      ///< R 前哨站血量。
    std::uint16_t ally_base_hp{};      ///< 己方基地血量。
    std::uint16_t outpost_b_hp{};      ///< B 前哨站血量。
    std::uint16_t enemy_base_hp{};     ///< 对方基地血量。
    std::uint16_t ally_control_degree{}; ///< 己方累计控制度。
    std::uint16_t enemy_control_degree{}; ///< 对方累计控制度。
};

/** 0x0101 场地事件数据（常规链路，1Hz）；两个 u32 为协议定义的原始位域。 */
struct EventData {
    /**
     * 事件位域 1（PDF 表 1-9）：
     * bit0 己方补给区激活；bit1-2 己方小能量机关(0 未激活/1 已激活/2 激活中)；
     * bit3-4 己方大能量机关；bit5-7 R 堡垒增益点(0 未激活/1 己方/2 对方/3 双方/4 非己方控制)；
     * bit8-10 B 堡垒增益点；bit11-13 R 基地增益点；bit14-16 B 基地增益点；
     * bit17 己方制高点；bit18-19 R 中央高地(0/1/2/3)；bit20-21 B 中央高地；
     * bit22-24 R 前哨增益点；bit25-27 B 前哨增益点；
     * bit28-29 R 前哨阵地控制状态(0 己方完全/1 己方临时/2 未控制)；
     * bit30-31 B 前哨阵地控制状态。
     */
    std::uint32_t event_data{};
    /**
     * 事件位域 2（PDF 表 1-9）：
     * bit0-1 R 基地阵地控制状态；bit2-3 B 基地阵地控制状态；
     * bit4-12 对方飞镖最后一次击中己方前哨/基地的时间（秒，0~420）；
     * bit13-15 该次击中的具体目标；bit16-17 R 高地控制区激活；bit18-19 R 高地控制区控制；
     * bit20-21 B 高地控制区激活；bit22-23 B 高地控制区控制；
     * bit24-25 中央控制区激活；bit26-27 中央控制区控制；其余位保留。
     */
    std::uint32_t event_data_2{};
};

/** 0x0104 裁判警告数据（己方判罚/判负触发，其余 1Hz）。 */
struct RefereeWarning {
    std::uint8_t level{};             ///< 己方最后一次判罚等级：1 双方黄牌、2 黄牌、3 红牌、4 判负。
    std::uint8_t offending_robot_id{}; ///< 最后一次违规的机器人 ID（红 1=1，蓝 1=101）；判负/双方黄牌为 0。
    std::uint8_t count{};             ///< 该机器人对应判罚等级的违规次数（开局默认 0）。
};

/** 0x0105 飞镖发射相关数据（常规链路，1Hz）。 */
struct DartInfo {
    std::uint8_t remaining_time{};  ///< 己方飞镖发射剩余时间，单位：秒。
    /**
     * 飞镖状态位域（u16）：
     * bit0-2 最近一次己方飞镖击中的目标（0 默认/1 R 前哨/2 基地固定/3 基地随机固定/4 基地随机移动/5 基地末端移动/6 B 前哨）；
     * bit3-5 对方最近被击中的目标累计被击中次数（最多 4）；bit6-8 当前选定的击打目标（0 默认或前哨/1~4 基地目标）；bit9-15 保留。
     */
    std::uint16_t info{};
};

/** 0x0201 机器人性能体系数据（常规链路，10Hz）。 */
struct RobotStatus {
    std::uint8_t robot_id{};          ///< 本机器人 ID（红方 1/3/4/5/6/7/8/9/10，蓝方 101...；见协议附录二）。
    std::uint8_t robot_level{};       ///< 机器人等级。
    std::uint16_t current_hp{};       ///< 当前血量。
    std::uint16_t maximum_hp{};       ///< 血量上限。
    std::uint16_t shooter_barrel_cooling_value{}; ///< 射击热量每秒冷却值（heat/s）。
    std::uint16_t shooter_barrel_heat_limit{};    ///< 射击热量上限。
    std::uint16_t chassis_power_limit{};          ///< 底盘功率上限，单位：W。
    float bullet_speed_limit{};       ///< 射击初速度上限，单位：m/s。
    /**
     * 电源管理模块输出状态位：bit0 gimbal 口（0 无输出/1 24V 输出）、
     * bit1 chassis 口、bit2 shooter 口；bit3-7 保留。
     */
    std::uint8_t power_management_outputs{};
};

/** 0x0202 实时底盘缓冲能量和射击热量数据（常规链路，10Hz）。 */
struct PowerHeatData {
    std::uint16_t reserved_0{};  ///< 协议保留字段 1，原样保留。
    std::uint16_t reserved_1{};  ///< 协议保留字段 2，原样保留。
    float reserved_2{};          ///< 协议保留字段 3（float），原样保留。
    std::uint16_t buffer_energy{};  ///< 缓冲能量，单位：J。
    std::uint16_t shooter_17mm_barrel_heat{}; ///< 17mm 发射机构当前射击热量。
    std::uint16_t shooter_42mm_barrel_heat{}; ///< 42mm 发射机构当前射击热量。
};

/** 0x0203 机器人位置数据（常规链路，1Hz）。 */
struct RobotPosition {
    float x{};      ///< 本机器人位置 x 坐标，单位：m。
    float y{};      ///< 本机器人位置 y 坐标，单位：m。
    float angle{};  ///< 本机器人测速模块朝向，单位：度；正北为 0°。
};

/** 0x0204 机器人增益数据（常规链路，3Hz）。 */
struct Buff {
    std::uint8_t recovery_buff{};    ///< 回血增益，百分比（10 表示每秒恢复血量上限的 10%）。
    std::uint16_t cooling_buff{};    ///< 射击热量冷却增益具体值（x 表示热量冷却增加 x/s）。
    std::uint8_t defence_buff{};     ///< 防御增益，百分比（50 表示 50% 防御增益）。
    std::uint8_t vulnerability_buff{}; ///< 负防御增益，百分比（30 表示 -30% 防御增益）。
    std::uint16_t attack_buff{};     ///< 攻击增益，百分比（50 表示 50% 攻击增益）。
};

/** 0x0206 伤害状态数据（受击后即时发送，本地判定）。 */
struct HurtData {
    std::uint8_t armor_id{};          ///< 装甲/测速模块 ID（0~15；非模块原因扣血时为 0）。
    std::uint8_t hp_deduction_reason{}; ///< 扣血类型：0 弹丸攻击装甲、1 装甲离线、2 超级电容管理模块离线、5 装甲受撞击。
    std::uint16_t hit_sequence{};     ///< 命中事件序号，每发命中递增 1。
    std::int16_t hit_position_x{};    ///< 命中位置 x 坐标，单位：mm（以装甲检测面左下角为原点，向右为正）。
    std::int16_t hit_position_y{};    ///< 命中位置 y 坐标，单位：mm（竖直向上为正）。
};

/** 0x0207 实时射击数据（弹丸发射后发送）。 */
struct ShootData {
    std::uint8_t bullet_type{};        ///< 弹丸类型：1 17mm 弹丸、2 42mm 弹丸。
    std::uint8_t shooter_number{};     ///< 发射机构 ID：1 17mm 发射机构、2 保留、3 42mm 发射机构。
    std::uint8_t launching_frequency{}; ///< 弹丸射速，单位：Hz。
    float initial_speed{};             ///< 弹丸初速度，单位：m/s。
};

/** 0x0208 允许发弹量与剩余金币数（常规链路，10Hz）。 */
struct ProjectileAllowance {
    std::uint16_t projectile_allowance_17mm{};  ///< 机器人自身拥有的 17mm 允许发弹量。
    std::uint16_t projectile_allowance_42mm{};  ///< 42mm 允许发弹量。
    std::uint16_t remaining_gold_coin{};        ///< 剩余金币数量。
    std::uint16_t projectile_allowance_fortress{}; ///< 堡垒增益点提供的储备允许发弹量（与实际是否激活堡垒无关）。
};

/** 0x0209 机器人 RFID 模块状态（常规链路，3Hz）；原始位域。 */
struct RfidStatus {
    /**
     * RFID 位域 1：bit0 己方补给区、bit1 己方装配区增益点、bit2 R 基地增益点、bit3 B 基地增益点、
     * bit4 R 堡垒增益点、bit5 B 堡垒增益点、bit6 R 中央高地、bit7 B 中央高地、
     * bit8 R 前哨增益点、bit9 B 前哨增益点、bit10 己方制高点；
     * bit11 R 高地控制区(RMUL)、bit12 B 高地控制区(RMUL)、bit13 中央控制区(RMUL)；
     * bit14/15 己方地形跨越(中央高地上下)、bit16/17 对方地形跨越(中央高地上下)、
     * bit18/19 己方公路上下、bit20/21 对方公路上下、bit22-24 己方隧道(近己方公路侧)、
     * bit25-30 隧道(近/远中央高地)地形跨越点；1 表示已检测到对应 RFID 卡。
     */
    std::uint32_t status{};
    /**
     * RFID 位域 2：对方隧道/公路/中央高地等其余地形跨越增益点检测状态（bit0 起，详见协议表 1-19）；
     * 1 表示已检测到对应 RFID 卡，赛外恒为 0。
     */
    std::uint16_t status_2{};
};

/** 0x020A 飞镖选手端指令数据（常规链路，3Hz）。 */
struct DartClientCommand {
    std::uint8_t launch_opening_status{}; ///< 飞镖发射站状态：0 已开启、1 关闭、2 正在开启或关闭中。
    std::uint8_t reserved{};              ///< 协议保留位，原样保留。
    std::uint16_t target_change_time{};   ///< 切换击打目标时的比赛剩余时间，单位：秒；未切换为 0。
    std::uint16_t latest_launch_command_time{}; ///< 最后一次操作手确定发射指令时的比赛剩余时间，单位：秒；初始 0。
};

/** 0x020B 地面机器人位置数据（常规链路，1Hz，发给己方哨兵）。 */
struct GroundRobotPosition {
    float heavyengineer_x{}; ///< 己方重装机器人位置 x，单位：m。
    float heavyengineer_y{}; ///< 己方重装机器人位置 y，单位：m。
    float reserved_0{};      ///< 协议保留位（原重装预留），原样保留。
    float reserved_1{};      ///< 协议保留位（原重装预留），原样保留。
    float standard_3_x{};    ///< 己方 3 号步兵机器人位置 x，单位：m。
    float standard_3_y{};    ///< 己方 3 号步兵机器人位置 y，单位：m。
    float standard_4_x{};    ///< 己方 4 号步兵机器人位置 x，单位：m。
    float standard_4_y{};    ///< 己方 4 号步兵机器人位置 y，单位：m。
    float reserved_2{};      ///< 协议保留位（原 5 号预留），原样保留。
    float reserved_3{};      ///< 协议保留位（原 5 号预留），原样保留。
};

/** 0x020C 雷达标记进度数据（常规链路，1Hz）。 */
struct RadarMarkData {
    /**
     * 标记状态位域（u16）：
     * bit0 对方 1 号重装易伤、bit1 保留、bit2 对方 3 号步兵易伤、bit3 对方 4 号步兵易伤、
     * bit4 保留、bit5 对方哨兵易伤；bit6 己方 1 号重装特殊标识、bit7 保留、
     * bit8 己方 3 号步兵特殊标识、bit9 己方 4 号步兵特殊标识、bit10 保留、bit11 己方哨兵特殊标识；
     * bit12-15 保留。对方标记进度≥100/己方进度≥50 时对应位为 1。
     */
    std::uint16_t mark_progress{};
};

/** 0x020D 哨兵自主决策信息同步（常规链路，1Hz，发给己方哨兵）。 */
struct SentryInfo {
    /**
     * 哨兵状态位域 1（u32）：
     * bit0-10 成功兑换的允许发弹量（不含远程兑换）；bit11-14 成功远程兑换发弹量次数；
     * bit15-18 成功远程兑换血量次数；bit19 当前可确认免费复活；bit20 当前可兑换立即复活；
     * bit21-30 兑换立即复活所需金币数；bit31 保留。
     */
    std::uint32_t info{};
    /**
     * 哨兵状态位域 2（u16）：
     * bit0 当前处于脱战状态；bit1-11 队伍 17mm 允许发弹量剩余可兑换数；
     * bit12-13 当前姿态（1 进攻/2 防御/3 移动）；bit14 己方能量机关可进入激活状态；
     * bit15 当前姿态是否为强化姿态。
     */
    std::uint16_t info_2{};
    /**
     * 哨兵状态位域 3（u64）：
     * bit0-7 进攻姿态弱化前剩余秒数；bit8-15 防御姿态弱化前剩余秒数；
     * bit16-23 移动姿态弱化前剩余秒数；bit24-31 保留；
     * bit32-39 强化进攻姿态剩余秒数；bit40-47 强化防御姿态剩余秒数；
     * bit48-55 强化移动姿态剩余秒数；bit56-63 保留。
     */
    std::uint64_t info_3{};
};

/** 0x020E 雷达自主决策信息同步（常规链路，1Hz，发给己方雷达）。 */
struct RadarInfo {
    /**
     * 雷达状态位域 1（u8）：bit0-1 拥有触发双倍易伤的机会次数（0~2）；
     * bit2 对方当前正在被触发双倍易伤；bit3-4 己方加密等级（1~3）；bit5 当前可修改密钥。
     */
    std::uint8_t info{};
    /**
     * 雷达状态位域 2（u8）：bit0 当前存在生效中的装甲加固区域；
     * bit1-3 雷达剩余装甲加固机会数；bit4-7 保留。
     */
    std::uint8_t info_2{};
    std::uint16_t fortify_center_x{}; ///< 当前生效圆形加固区域圆心 x 坐标，单位：mm。
    std::uint16_t fortify_center_y{}; ///< 当前生效圆形加固区域圆心 y 坐标，单位：mm。
    std::uint16_t fortify_radius{};   ///< 当前生效圆形加固区域半径，单位：mm。
};

/** 0x0301/0x0101~0x0110 的 15 字节图形配置（也用于机器人发送端构造绘图帧）。 */
struct Graphic {
    std::array<std::uint8_t, 3> name{}; ///< 图形名（3 字节），在删除/修改等操作中作为索引。
    std::uint8_t operate_type{};  ///< 图形操作（3 bit）：0 空操作、1 增加、2 修改、3 删除。
    std::uint8_t figure_type{};   ///< 图形类型（3 bit）：0 直线、1 矩形、2 正圆、3 椭圆、4 圆弧、5 浮点数、6 整型数、7 字符。
    std::uint8_t layer{};         ///< 图层数（4 bit，0~9）。
    std::uint8_t color{};         ///< 颜色（4 bit）：0 红/蓝（己方颜色）、1 黄、2 绿、3 橙、4 紫红、5 粉、6 青、7 黑、8 白。
    std::uint16_t details_a{};    ///< 图形细节参数 A（9 bit），含义随 figure_type 变化（如起止角度；见协议表 1-28）。
    std::uint16_t details_b{};    ///< 图形细节参数 B（9 bit），含义随 figure_type 变化（见协议表 1-28）。
    std::uint16_t width{};        ///< 线宽（10 bit）；建议字体大小与线宽比例为 10:1。
    std::uint16_t start_x{};      ///< 起点/圆心 x 坐标（11 bit，屏幕坐标 0~1919，左下角为原点）。
    std::uint16_t start_y{};      ///< 起点/圆心 y 坐标（11 bit，屏幕坐标 0~1079，左下角为原点）。
    std::uint16_t details_c{};    ///< 图形细节参数 C（10 bit），含义随 figure_type 变化（如字体大小/半径；见协议表 1-28）。
    std::uint16_t details_d{};    ///< 图形细节参数 D（11 bit），含义随 figure_type 变化（如终点 x 坐标；见协议表 1-28）。
    std::uint16_t details_e{};    ///< 图形细节参数 E（11 bit），含义随 figure_type 变化（如终点 y 坐标；见协议表 1-28）。
};

/** InteractionData.kind 对应的 0x0301 子内容类别。 */
enum class InteractionKind : std::uint8_t {
    Unknown,          ///< 未识别的开放子内容 ID；仍保留原始载荷。
    LayerDelete,      ///< 0x0100 删除图层/删除全部。
    DrawFigures,      ///< 0x0101~0x0104 绘制 1/2/5/7 个图形。
    CustomCharacter,  ///< 0x0110 绘制字符图形。
    SentryCommand,    ///< 0x0120 哨兵自主决策指令。
    RadarCommand,     ///< 0x0121 雷达自主决策指令。
    RobotToRobot,     ///< 0x0200~0x02FF 机器人之间自定义通信。
};

/** 0x0301 机器人交互数据的解码结果；按 subcommand 只填充对应字段。 */
struct InteractionData {
    std::uint16_t subcommand{};  ///< 子内容 ID（0x0100/0101~0104/0110/0120/0121/0200~02FF 等）。
    std::uint16_t sender_id{};   ///< 发送者 ID（机器人 ID 或选手端 ID；见协议附录二）。
    std::uint16_t receiver_id{}; ///< 接收者 ID（机器人 ID、选手端 ID 或 0x8080 服务器）。
    InteractionKind kind{InteractionKind::Unknown}; ///< 根据 subcommand 解析出的类别。
    std::uint8_t payload_length{}; ///< 实际内容长度（data.size() − 6，0~112）；固定 118B 补零帧时为 112。
    std::array<std::uint8_t, kMaxInteractionPayload> raw_payload{}; ///< 内容段原始字节（按 payload_length 有效，其余为 0）。
    std::uint8_t delete_type{};  ///< 0x0100 删除操作：0 空操作、1 删除图层、2 删除所有。
    std::uint8_t layer{};        ///< 0x0100 图层数（0~9）。
    std::uint8_t figure_count{}; ///< 0x0101~0x0104 的图形个数：1/2/5/7。
    std::array<Graphic, 7> figures{}; ///< 0x0101~0x0104 解码出的图形列表（前 figure_count 个有效）。
    Graphic character_graphic{}; ///< 0x0110 字符图形配置（15B）。
    std::array<std::uint8_t, 30> character_data{}; ///< 0x0110 字符内容 30B（UTF-16 编码，原样保留）。
    std::uint32_t sentry_command{}; ///< 0x0120 哨兵自主决策指令原始 u32（位定义见协议表 1-33）。
    std::uint8_t radar_command{}; ///< 0x0121 雷达是否确认触发双倍易伤（递增请求计数）。
    std::uint8_t password_command{}; ///< 0x0121 密钥指令类型（byte1）：1 更新己方密钥、2 验证对方密钥。
    std::array<std::uint8_t, 6> password{}; ///< 0x0121 密钥/验证 6 字节 ASCII 字符。
    std::uint8_t armor_fortify_command{}; ///< 0x0121 是否确认使用装甲加固机会（递增请求计数）。
    std::uint16_t fortify_center_x{}; ///< 0x0121 圆形加固区域圆心 x 坐标，单位：mm。
    std::uint16_t fortify_center_y{}; ///< 0x0121 圆形加固区域圆心 y 坐标，单位：mm。
};

/** 0x0303 选手端小地图交互数据（常规链路，选手端触发；服务器会连发 5 次并 1Hz 重发）。 */
struct MapInteraction {
    float target_position_x{}; ///< 目标位置 x 轴坐标，单位：m；发送机器人 ID 时为 0。
    float target_position_y{}; ///< 目标位置 y 轴坐标，单位：m；发送机器人 ID 时为 0。
    std::uint8_t keyboard{};   ///< 云台手按下的键盘按键通用键值；无按键为 0。
    std::uint8_t target_robot_id{}; ///< 对方机器人 ID（点击对方头像时有效）；发送坐标数据时为 0。
    std::uint16_t source_id{}; ///< 信息来源 ID（发送该数据的操作手/机器人 ID；见协议附录二）。
};

/** 0x0311 自定义终端下发给机器人的自定义指令（图传链路，60B 原始载荷，无重传）。 */
struct VideoCustomCommand {
    std::array<std::uint8_t, kVideoCommandLength> data{}; ///< 60 字节原始自定义指令（CustomControl.data，内部语义由应用约定）。
};

/** 图传 21B VT03/VT13 遥控帧中的键鼠部分（对应自定义终端协议 KeyboardMouseControl 字段）。 */
struct KeyboardMouseControl {
    std::int32_t mouse_x{}; ///< 鼠标 X 轴移动速度（线路上为有符号 16 位，扩展到 int32）；负值向左，正值向右。
    std::int32_t mouse_y{}; ///< 鼠标 Y 轴移动速度（线路上为有符号 16 位，扩展到 int32）；负值按 VT 手册表示向后移动。
    std::int32_t mouse_z{}; ///< 鼠标滚轮/ Z 轴速度（线路上为有符号 16 位，扩展到 int32）；负值向后滚动。
    bool left_button_down{};   ///< 鼠标左键是否按下（true=按下）。
    bool right_button_down{};  ///< 鼠标右键是否按下（true=按下）。
    bool middle_button_down{}; ///< 鼠标中键是否按下（true=按下）。
    /**
     * 键盘按键位掩码（仅低 16 位有效；线路 bit0~15 原样保留）：
     * bit0 W、bit1 S、bit2 A、bit3 D、bit4 Shift、bit5 Ctrl、bit6 Q、bit7 E、
     * bit8 R、bit9 F、bit10 G、bit11 Z、bit12 X、bit13 C、bit14 V、bit15 B；1=按下。
     */
    std::uint32_t keyboard_value{};
};

/** VT03/VT13 图传 21B 遥控帧解码后的完整状态（14ms/帧，921600 8N1，0xA9 0x53 帧头）。 */
struct RemoteControlState {
    std::uint16_t right_horizontal_raw{}; ///< 右摇杆水平通道（ch0）原始值，11 bit（364~1684，中位 1024）。
    std::uint16_t right_vertical_raw{};   ///< 右摇杆竖直通道（ch1）原始值，11 bit（364~1684，中位 1024）。
    std::uint16_t left_vertical_raw{};    ///< 左摇杆竖直通道（ch2）原始值，11 bit（364~1684，中位 1024）。
    std::uint16_t left_horizontal_raw{};  ///< 左摇杆水平通道（ch3）原始值，11 bit（364~1684，中位 1024）。
    std::uint16_t wheel_raw{};            ///< 拨轮位置原始值，11 bit（364~1684，中位 1024）。
    std::uint8_t switch_pos{};            ///< 三挡切换开关位置：0 C、1 N、2 S。
    bool pause{};                         ///< 暂停按键是否按下（true=按下）。
    bool custom_left{};                   ///< 左侧自定义按键是否按下（true=按下）。
    bool custom_right{};                  ///< 右侧自定义按键是否按下（true=按下）。
    bool trigger{};                       ///< 扳机键是否按下（true=按下）。
    KeyboardMouseControl keyboard_mouse{}; ///< 鼠标三轴/三键与 16 位键盘掩码。
};

/** 裁判系统解码后的最新数据缓存；每个 has_* 标志表示对应命令至少成功接收过一次（粘性，不随断线清除）。 */
struct RefereeData {
    bool has_game_status{};         ///< 是否收到过 0x0001 比赛状态。
    bool has_game_result{};         ///< 是否收到过 0x0002 比赛结果。
    bool has_game_robot_hp{};       ///< 是否收到过 0x0003 机器人血量。
    bool has_event_data{};          ///< 是否收到过 0x0101 场地事件。
    bool has_warning{};             ///< 是否收到过 0x0104 裁判警告。
    bool has_dart_info{};           ///< 是否收到过 0x0105 飞镖信息。
    bool has_robot_status{};        ///< 是否收到过 0x0201 机器人性能体系数据。
    bool has_power_heat{};          ///< 是否收到过 0x0202 缓冲能量/射击热量。
    bool has_robot_position{};      ///< 是否收到过 0x0203 机器人位置。
    bool has_buff{};                ///< 是否收到过 0x0204 机器人增益。
    bool has_hurt{};                ///< 是否收到过 0x0206 伤害状态。
    bool has_shoot{};               ///< 是否收到过 0x0207 实时射击。
    bool has_projectile_allowance{}; ///< 是否收到过 0x0208 允许发弹量/金币。
    bool has_rfid_status{};         ///< 是否收到过 0x0209 RFID 状态。
    bool has_dart_client_command{}; ///< 是否收到过 0x020A 飞镖选手端指令。
    bool has_ground_robot_position{}; ///< 是否收到过 0x020B 地面机器人位置。
    bool has_radar_mark{};          ///< 是否收到过 0x020C 雷达标记进度。
    bool has_sentry_info{};         ///< 是否收到过 0x020D 哨兵自主决策信息。
    bool has_radar_info{};          ///< 是否收到过 0x020E 雷达自主决策信息。
    bool has_interaction{};         ///< 是否收到过 0x0301 机器人交互数据（UI 绘图/字符/哨兵/雷达/机器人间）。
    bool has_map_interaction{};     ///< 是否收到过 0x0303 小地图交互数据。
    bool has_video_command{};       ///< 是否收到过图传 0x0311 自定义指令（仅 Video 模式）。
    bool has_remote_control{};     ///< 是否收到过 VT03/VT13 21B 键鼠遥控帧（仅 Video 模式）。

    GameStatus game_status{};    ///< 0x0001 比赛状态（1Hz）。
    GameResult game_result{};    ///< 0x0002 比赛结果（比赛结束时）。
    GameRobotHp game_robot_hp{}; ///< 0x0003 机器人血量（3Hz）。
    EventData event_data{};      ///< 0x0101 场地事件（1Hz）。
    RefereeWarning warning{};    ///< 0x0104 裁判警告（判罚触发/1Hz）。
    DartInfo dart_info{};        ///< 0x0105 飞镖信息（1Hz）。
    RobotStatus robot_status{};  ///< 0x0201 机器人性能体系（10Hz）。
    PowerHeatData power_heat{};  ///< 0x0202 缓冲能量与射击热量（10Hz）。
    RobotPosition robot_position{}; ///< 0x0203 机器人位置（1Hz）。
    Buff buff{};                 ///< 0x0204 机器人增益（3Hz）。
    HurtData hurt{};             ///< 0x0206 伤害状态（受击后）。
    ShootData shoot{};           ///< 0x0207 实时射击（发射后）。
    ProjectileAllowance projectile_allowance{}; ///< 0x0208 允许发弹量与金币（10Hz）。
    RfidStatus rfid_status{};    ///< 0x0209 RFID 模块状态（3Hz）。
    DartClientCommand dart_client_command{}; ///< 0x020A 飞镖选手端指令（3Hz）。
    GroundRobotPosition ground_robot_position{}; ///< 0x020B 地面机器人位置（1Hz）。
    RadarMarkData radar_mark{};  ///< 0x020C 雷达标记进度（1Hz）。
    SentryInfo sentry_info{};    ///< 0x020D 哨兵自主决策信息（1Hz）。
    RadarInfo radar_info{};      ///< 0x020E 雷达自主决策信息（1Hz）。
    InteractionData interaction{}; ///< 0x0301 机器人交互数据最新解码结果。
    MapInteraction map_interaction{}; ///< 0x0303 小地图交互数据（选手端触发）。
    VideoCustomCommand video_command{}; ///< 0x0311 图传自定义指令原始 60B（仅 Video）。
    RemoteControlState remote_control{}; ///< VT03/VT13 图传键鼠+摇杆完整状态（仅 Video）。
};

/** 机器人发送 0x0301 交互帧时使用的发送者/接收者 ID。 */
struct InteractionTarget {
    std::uint16_t sender_id{};   ///< 发送者 ID：机器人自身 ID（须与自身 ID 匹配；见协议附录二）。
    std::uint16_t receiver_id{}; ///< 接收者 ID：选手端 ID（如 0x0101）、机器人 ID 或服务器 0x8080。
};

/** 0x0301/0x0121 雷达自主决策指令内容（13 字节）。 */
struct RadarCommandData {
    std::uint8_t radar_cmd{};     ///< 雷达是否确认触发双倍易伤（递增请求计数，成功后 +1，非法递减）。
    std::uint8_t password_command{}; ///< 密钥指令类型（byte1）：1 更新己方密钥、2 验证对方密钥。
    std::array<std::uint8_t, 6> password{}; ///< 6 字节 ASCII 密钥值（byte2~7）。
    std::uint8_t armor_fortify_command{}; ///< 是否确认使用装甲加固机会（递增请求计数）。
    std::uint16_t fortify_center_x{}; ///< 圆形加固区域圆心 x 坐标，单位：mm。
    std::uint16_t fortify_center_y{}; ///< 圆形加固区域圆心 y 坐标，单位：mm。
};

/** 0x0305 雷达/小地图机器人位置数据（常规链路，≤5Hz；48 字节 = 24×u16，单位 cm）。 */
struct MapRobotData {
    std::uint16_t opponent_heavyengineer_x{}; ///< 对方重装机器人 x 坐标，单位：cm。
    std::uint16_t opponent_heavyengineer_y{}; ///< 对方重装机器人 y 坐标，单位：cm。
    std::uint16_t reserved_0{}; ///< 保留位 0，发送时置 0。
    std::uint16_t reserved_1{}; ///< 保留位 1，发送时置 0。
    std::uint16_t opponent_infantry_3_x{}; ///< 对方 3 号步兵机器人 x 坐标，单位：cm。
    std::uint16_t opponent_infantry_3_y{}; ///< 对方 3 号步兵机器人 y 坐标，单位：cm。
    std::uint16_t opponent_infantry_4_x{}; ///< 对方 4 号步兵机器人 x 坐标，单位：cm。
    std::uint16_t opponent_infantry_4_y{}; ///< 对方 4 号步兵机器人 y 坐标，单位：cm。
    std::uint16_t reserved_2{}; ///< 保留位 2，发送时置 0。
    std::uint16_t reserved_3{}; ///< 保留位 3，发送时置 0。
    std::uint16_t opponent_sentry_x{}; ///< 对方哨兵机器人 x 坐标，单位：cm。
    std::uint16_t opponent_sentry_y{}; ///< 对方哨兵机器人 y 坐标，单位：cm。
    std::uint16_t ally_heavy_x{}; ///< 己方重装机器人 x 坐标，单位：cm。
    std::uint16_t ally_heavy_y{}; ///< 己方重装机器人 y 坐标，单位：cm。
    std::uint16_t reserved_4{}; ///< 保留位 4，发送时置 0。
    std::uint16_t reserved_5{}; ///< 保留位 5，发送时置 0。
    std::uint16_t ally_infantry_3_x{}; ///< 己方 3 号步兵机器人 x 坐标，单位：cm。
    std::uint16_t ally_infantry_3_y{}; ///< 己方 3 号步兵机器人 y 坐标，单位：cm。
    std::uint16_t ally_infantry_4_x{}; ///< 己方 4 号步兵机器人 x 坐标，单位：cm。
    std::uint16_t ally_infantry_4_y{}; ///< 己方 4 号步兵机器人 y 坐标，单位：cm。
    std::uint16_t reserved_6{}; ///< 保留位 6，发送时置 0。
    std::uint16_t reserved_7{}; ///< 保留位 7，发送时置 0。
    std::uint16_t ally_sentry_x{}; ///< 己方哨兵机器人 x 坐标，单位：cm。
    std::uint16_t ally_sentry_y{}; ///< 己方哨兵机器人 y 坐标，单位：cm。
};

/** 0x0307 小地图路径数据（常规链路，≤1Hz，105 字节；由哨兵/半自动机器人发给对应选手端）。 */
struct MapPathData {
    std::uint8_t intention{}; ///< 意图：1 到目标点攻击、2 到目标点防守、3 移动到目标点（服务端校验 1~3）。
    std::uint16_t start_x{};  ///< 路径起点 x 坐标，单位：dm（小地图左下角为原点，向右为正）。
    std::uint16_t start_y{};  ///< 路径起点 y 坐标，单位：dm（竖直向上为正）。
    std::array<std::int8_t, 49> delta_x{}; ///< 路径点 x 增量数组（49 点，相对上一点，单位 dm，有符号）。
    std::array<std::int8_t, 49> delta_y{}; ///< 路径点 y 增量数组（49 点，相对上一点，单位 dm，有符号）。
    std::uint16_t sender_id{}; ///< 发送者机器人 ID（须与自身 ID 匹配；见协议附录二）。
};

/** 协议解码统计。 */
struct DecodeStats {
    std::uint32_t accepted{};             ///< decode 返回 Accepted 的帧数。
    std::uint32_t unknown_commands{};     ///< 未知命令/子命令计数（当前标准命令白名单外会先计入 Unsupported）。
    std::uint32_t unsupported_for_link{}; ///< 命令存在但不属于当前链路模式（如 Video 收到常规命令）。
    std::uint32_t payload_length_errors{}; ///< 命令属于当前链路但 data 长度不符合协议（或交互内容长度错误）。
};

/** decode() 的解码结果。 */
enum class DecodeResult : std::uint8_t {
    Accepted,       ///< 命令/长度有效，数据已写入 RefereeData。
    Unknown,        ///< 未知命令/子命令（当前路径下可能被归类为 Unsupported）。
    Unsupported,    ///< 命令不属于当前 LinkMode（如 Video 下收到常规命令或 0x0310）。
    InvalidLength,  ///< 命令属于当前链路，但 data 长度与协议不符。
};

/** 解码一帧裁判帧到 RefereeData（按 LinkMode 校验命令归属与数据长度）。 */
DecodeResult decode(const FrameView& frame, LinkMode mode, RefereeData& data) noexcept;

// Robot -> referee frame encoding.
/**
 * 将 cmd_id + data 编码为一帧裁判帧（A5 + u16 len + seq + CRC8 + u16 cmd + data + CRC16）。
 * @param cmd_id 命令码。
 * @param sequence 帧头 seq 包序号（0~255）。
 * @param data data 段内容，长度 ≤ 300。
 * @param out 输出缓冲区，至少需要 9 + data.size() 字节。
 * @return 写入的帧总长度；data 超长或 out 不足时返回 0。
 */
std::size_t encodeFrame(std::uint16_t cmd_id, std::uint8_t sequence,
                        std::span<const std::uint8_t> data,
                        std::span<std::uint8_t> out) noexcept;
/**
 * 将 Graphic 按协议 15 字节格式编码（与 decodeGraphic 互逆）。
 * @param graphic 图形配置；各字段须在协议位宽内（layer≤9、color≤15、width≤1023 等）。
 * @param out 输出 15 字节；校验失败时不修改。
 * @return 字段超范围时返回 false。
 */
bool encodeGraphic(const Graphic& graphic, std::span<std::uint8_t, 15> out) noexcept;

}  // namespace referee
