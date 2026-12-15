#pragma once

#include "referee_protocol.hpp"
#include "usart.h"
#include "referee_build_config.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace referee {

/** 裁判系统串口绑定：指定 UART 句柄与链路模式（Standard=115200，Video=921600）。 */
struct RefereePortBinding {
    UART_HandleTypeDef* uart{}; ///< 已由 CubeMX 初始化好的 UART 句柄（底盘 UART8 或云台 UART9）。
    LinkMode mode{};             ///< 链路模式：Standard 仅常规链路；Video 同时解析 0x0311 与 21B 键鼠遥控帧。
};

/**
 * 编译期绑定 UART 与链路模式，并静态校验实际配置波特率：
 * Standard 要求 115200，Video 要求 921600（来自 CMake 从 .ioc/usart.c 生成的 ConfiguredUartBaud）。
 */
template <UART_HandleTypeDef& Uart, LinkMode Mode>
consteval RefereePortBinding bindPort() {
    constexpr std::uint32_t required_baud =
        Mode == LinkMode::Standard ? 115200U : 921600U;
    static_assert(ConfiguredUartBaud<&Uart>::value == required_baud,
                  "Referee UART baud rate does not match the selected link mode");
    return {&Uart, Mode};
}

/**
 * 机器人端裁判系统服务：负责 UART DMA 收发、帧解析/解码、图传键鼠遥控解析、
 * 发送队列与错误恢复。收发均通过中断 + 非阻塞队列完成，主循环只需周期调用 poll()。
 */
class RefereeService final {
public:
    /** 接收 DMA 缓冲大小（字节）；需同时容纳 309B 最大裁判帧与 21B 遥控帧。 */
    static constexpr std::uint16_t kRxBufferSize = 512U;
    /** 发送环形队列槽位数；每槽可容纳一帧最大 309B 的裁判帧（位于 .RAM_D2）。 */
    static constexpr std::uint8_t kTxQueueDepth = 4U;

    /** 发送队列/限频/校验统计，可通过 probe().tx 读取。 */
    struct TxStats {
        std::uint32_t queued{};        ///< 成功入队的帧数（含之后启动失败的帧）。
        std::uint32_t sent{};          ///< 已通过 HAL_UART_TxCpltCallback 确认发送完成的帧数。
        std::uint32_t queue_full{};    ///< 因 4 槽队列已满而丢弃新帧的次数。
        std::uint32_t rate_limited{};  ///< 因未达到命令最小发送间隔而被拒绝的次数。
        std::uint32_t invalid{};       ///< 参数非法（空数据、超长、非法图形/意图等）的次数。
        std::uint32_t link_rejected{}; ///< 命令不属于当前 LinkMode 被拒绝的次数（如 Video 下调用 0x0301）。
        std::uint32_t errors{};        ///< DMA 启动失败/发送错误/错误恢复时丢弃队列的累计错误次数。
    };

    /** probe() 返回的一致快照；所有字段在 IrqGuard 临界区内拷贝，可直接跨业务使用。 */
    struct Probe {
        UART_HandleTypeDef* uart{};      ///< 绑定的 UART 句柄。
        LinkMode mode{};                 ///< 当前链路模式。
        bool registered{};               ///< 是否已成功注册到 uart_bsp 端口表。
        bool ready{};                    ///< init() 是否成功且服务处于可用状态。
        std::uint32_t last_rx_ms{};      ///< 最近一次收到并 Accepted 的裁判帧的主机时间（HAL_GetTick，ms）；未收到为 0。
        std::uint32_t remote_last_rx_ms{}; ///< 最近一次收到有效 21B 键鼠遥控帧的主机时间（ms）；Standard 模式恒为 0。
        std::uint32_t uart_errors{};     ///< UART 错误回调累计次数（含对端/其他 uart 的计数，见 onError）。
        std::uint32_t rearm_errors{};    ///< 接收 DMA 重挂（HAL_UARTEx_ReceiveToIdle_DMA）失败次数。
        ParserStats parser{};            ///< 帧解析统计：裁判帧/遥控帧数量、CRC/长度错误、重同步字节等。
        DecodeStats decoder{};           ///< 帧解码统计：Accepted/Unsupported/InvalidLength 计数。
        TxStats tx{};                    ///< 发送统计：入队、完成、队列满、限频、非法/错误等。
        RefereeData data{};              ///< 最新解码数据：23 组比赛数据 + UI 交互 + 图传指令 + 键鼠遥控。
    };

    /**
     * 构造服务：仅向 uart_bsp 注册端口和回调，不启动 DMA；真正启动需调用 init()。
     * 传入 binding 必须来自 bindPort() 或手工保证波特率/模式匹配。
     */
    explicit RefereeService(RefereePortBinding binding) noexcept;
    RefereeService(const RefereeService&) = delete;
    RefereeService& operator=(const RefereeService&) = delete;
    /** 注销 uart_bsp 端口；若本实例为当前活跃服务则中止 RX/TX。 */
    ~RefereeService() noexcept;

    /**
     * 初始化并启动接收：校验端口/句柄/波特率/单活约束，清空 TX 队列与统计，挂载 ReceiveToIdle DMA。
     * @return 成功返回 true；失败返回 false（App::Init 会转 Error_Handler）。重复调用直接返回 true。
     */
    bool init() noexcept;
    /**
     * 主循环周期调用：处理 RX/TX 错误恢复；RX 重挂失败时以 10ms 节流重试；推进 TX 错误后的队列重启。
     * 正常收发由 DMA/中断回调驱动，不依赖轮询；但错误恢复需要业务在 Loop/Tick 中周期调用。
     */
    void poll() noexcept;
    /**
     * 读取一致快照（内部短暂关中断拷贝全部数据/统计）；业务应每拍调用一次后复用返回值，
     * 不要跨循环保存返回内部引用，也不要在 ISR 中调用。
     * @return 包含 data、在线时间戳、解析/解码/发送统计的 Probe 值拷贝。
     */
    [[nodiscard]] Probe probe() const noexcept;
    /**
     * 判断常规裁判帧链路是否在线：ready 且收到过 Accepted 裁判帧且距今 ≤ timeout_ms。
     * 注意只看“最近任意有效裁判帧”，不代表每条命令都新鲜。
     * @param timeout_ms 超时阈值（ms），使用 HAL_GetTick 无符号回绕差。
     */
    [[nodiscard]] bool online(std::uint32_t timeout_ms) const noexcept;
    /**
     * 判断图传键鼠遥控是否在线：Video 模式且收到过有效 21B 遥控帧且距今 ≤ timeout_ms。
     * 与 online() 的裁判帧时间戳独立；Standard 模式恒为 false。
     * @param timeout_ms 超时阈值（ms）。
     */
    [[nodiscard]] bool remoteOnline(std::uint32_t timeout_ms) const noexcept;

    // Robot -> referee interfaces. All are non-blocking queue enqueue operations.
    // Standard link (UART8): 0x0301 / 0x0305 / 0x0307 / 0x0308.
    // Video link (UART9): 0x0310 only.
    /**
     * 0x0301/0x0100 删除指定图层（delete_type=1）。
     * @param target 发送者（机器人自身 ID）/接收者（对应选手端 ID）ID。
     * @param layer 图层号 0~9。
     * @return 成功入队返回 true；图层非法/限频/队列满/非 Standard 链路返回 false（详见 tx 统计）。
     */
    bool deleteLayer(InteractionTarget target, std::uint8_t layer) noexcept;
    /**
     * 0x0301/0x0100 删除全部图层（delete_type=2，layer=0）。
     * @param target 发送者/接收者 ID。
     * @return 成功入队返回 true。
     */
    bool deleteAllLayers(InteractionTarget target) noexcept;
    /**
     * 0x0301 绘制 1/2/5/7 个图形：根据 figures.size() 自动选择 0x0101/0102/0103/0104。
     * 每个 Graphic 按 15B 位域编码；数量不是 1/2/5/7 或字段超范围时返回 false。
     * @param target 发送者/接收者 ID。
     * @param figures 图形列表（span 指向调用方内存，入队时即完成拷贝）。
     * @return 成功入队返回 true。
     */
    bool drawFigures(InteractionTarget target, std::span<const Graphic> figures) noexcept;
    /**
     * 0x0301/0x0110 绘制字符图形：15B 字符配置 + 30B UTF-16 字符（不足 30B 补零）。
     * @param target 发送者/接收者 ID。
     * @param graphic 字符配置（figure_type 通常为 7=字符；字段超范围失败）。
     * @param utf16le 字符内容原始字节（UTF-16LE），长度 ≤30B；由调用方负责编码。
     * @return 成功入队返回 true。
     */
    bool drawCharacter(InteractionTarget target, const Graphic& graphic,
                       std::span<const std::uint8_t> utf16le) noexcept;
    /**
     * 0x0301/0x0120 哨兵自主决策指令（4B，位定义见 RefereeData.sentry_info）。
     * @param target 发送者机器人 ID；接收者通常为 0x8080 服务器。
     * @param command 原始 u32 指令位域。
     * @return 成功入队返回 true。
     */
    bool sendSentryCommand(InteractionTarget target, std::uint32_t command) noexcept;
    /**
     * 0x0301/0x0121 雷达自主决策指令（13B）。
     * @param target 发送者机器人 ID；接收者通常为 0x8080 服务器。
     * @param command 雷达指令内容（触发易伤/密钥/装甲加固）。
     * @return 成功入队返回 true。
     */
    bool sendRadarCommand(InteractionTarget target, const RadarCommandData& command) noexcept;
    /**
     * 0x0301 机器人间自定义通信（子内容 ID 0x0200~0x02FF，内容 ≤112B）。
     * @param target 发送者/接收者机器人 ID。
     * @param sub_id 子内容 ID（0x0200~0x02FF）。
     * @param payload 自定义内容（可为空，最大 112B）。
     * @return 子 ID/长度非法或入队失败返回 false。
     */
    bool sendRobotToRobot(InteractionTarget target, std::uint16_t sub_id,
                          std::span<const std::uint8_t> payload) noexcept;
    /**
     * 0x0305 发送小地图雷达/机器人位置数据（48B，≤5Hz）。
     * @param data 24 个 uint16 字段（坐标单位 cm）；需在 Standard 链路调用。
     * @return 成功入队返回 true。
     */
    bool sendMapRobotData(const MapRobotData& data) noexcept;
    /**
     * 0x0307 发送小地图路径数据（105B，≤1Hz）。
     * @param data 意图、起点、49 组增量、发送者 ID；intention 必须为 1~3。
     * @return 成功入队返回 true。
     */
    bool sendMapPath(const MapPathData& data) noexcept;
    /**
     * 0x0308 向己方选手端发送自定义消息（sender/receiver u16 + 30B UTF-16 文本，≤3Hz）。
     * @param sender_id 发送者机器人 ID。
     * @param receiver_id 接收者选手端 ID。
     * @param utf16le 消息文本原始字节，长度 ≤30B，不足补零。
     * @return 成功入队返回 true。
     */
    bool sendCustomMessage(std::uint16_t sender_id, std::uint16_t receiver_id,
                           std::span<const std::uint8_t> utf16le) noexcept;
    /**
     * 0x0310 图传链路向自定义终端发送自定义数据（300B，≤50Hz）。
     * @param data 原始载荷 1~300B；不足 300B 时尾部补零，超长/为空返回 false。
     * @return 成功入队返回 true；仅 Video 模式允许。
     */
    bool sendVideoCustomData(std::span<const std::uint8_t> data) noexcept;

private:
    static void rxTrampoline(void* context, UART_HandleTypeDef* uart,
                             std::uint16_t size) noexcept;
    static void errorTrampoline(void* context, UART_HandleTypeDef* uart) noexcept;
    static void frameTrampoline(void* context, const FrameView& frame) noexcept;
    static void remoteTrampoline(void* context, const RemoteControlState& remote) noexcept;
    static void txCompleteTrampoline(void* context, UART_HandleTypeDef* uart) noexcept;

    void onRxEvent(UART_HandleTypeDef* uart, std::uint16_t size) noexcept;
    void onError(UART_HandleTypeDef* uart) noexcept;
    void onFrame(const FrameView& frame) noexcept;
    void onRemote(const RemoteControlState& remote) noexcept;
    void onTxComplete(UART_HandleTypeDef* uart) noexcept;
    bool arm() noexcept;
    bool enqueueFrame(std::uint16_t cmd_id, std::span<const std::uint8_t> data) noexcept;
    bool sendInteraction(std::uint16_t subcommand, InteractionTarget target,
                         std::span<const std::uint8_t> content) noexcept;
    void startNextTxLocked() noexcept;
    void noteInvalidTx() noexcept;

    UART_HandleTypeDef* uart_{};           ///< 绑定的 UART 句柄。
    const LinkMode mode_{};                ///< 构造时确定的链路模式。
    std::uint8_t port_id_{0xFFU};          ///< uart_bsp 注册 ID（0xFF 表示未注册）。
    bool ready_{};                         ///< init() 成功后为 true。
    std::uint32_t last_rx_ms_{};           ///< 最近 Accepted 裁判帧时间戳（ms）。
    std::uint32_t remote_last_rx_ms_{};    ///< 最近有效 21B 遥控帧时间戳（ms）。
    std::uint32_t uart_errors_{};          ///< UART 错误回调累计计数。
    std::uint32_t rearm_errors_{};         ///< RX DMA 重挂失败累计计数。
    FrameParser parser_;                   ///< 同一解析器：Standard 解析裁判帧；Video 联解析裁判帧+遥控帧。
    DecodeStats decoder_{};                ///< 解码统计。
    TxStats tx_stats_{};                   ///< 发送统计。
    RefereeData data_{};                   ///< 最新解码数据缓存（ISR 写、probe 临界区读）。
    std::uint8_t tx_head_{};               ///< TX 环形队列头（最早待发/在飞槽位下标）。
    std::uint8_t tx_tail_{};               ///< TX 环形队列尾（下一个空闲槽位下标）。
    std::uint8_t tx_count_{};              ///< 队列中帧数（含在飞帧，0~4）。
    std::uint8_t tx_inflight_{0xFFU};      ///< 正在 DMA 发送的槽位下标；0xFF 表示空闲。
    std::uint8_t tx_seq_{};                ///< 下一帧使用的 seq 包序号（0~255 回绕）。
    std::array<std::uint32_t, 5> tx_last_ms_{}; ///< 5 个频率桶（0x0301/0305/0307/0308/0310）上次入队时间戳。
    std::array<bool, 5> tx_has_sent_{};    ///< 5 个频率桶是否已发送过（用于首次发送不受限）。
    bool tx_error_pending_{};              ///< 置位表示 TX 路径错误待 poll() 收尾。
    bool rx_error_pending_{};              ///< 置位表示 RX 线错误待 poll() 重挂。
    volatile bool rx_armed_{};             ///< RX DMA 当前是否已成功挂载（供 poll 重试）。
    std::uint32_t rx_rearm_attempt_ms_{};  ///< 上次尝试重挂 RX 的时间戳（ms，10ms 节流）。
};

}  // namespace referee
