#pragma once

// 加热器的硬件抽象：控制策略只依赖占空比接口，不直接访问定时器寄存器。
class Heater {
public:
    virtual ~Heater() = default;
    // 以百分比 0..100 设置硬件输出上限并启动；失败必须保持输出关闭。
    virtual bool init(float max_duty_percent) noexcept = 0;
    // 请求占空比百分比；超过初始化时配置的上限会被驱动层再次限制。
    virtual bool setDutyPercent(float duty_percent) noexcept = 0;
    // 立即关闭输出；需要重新调用 init() 才能恢复。
    virtual void forceOff() noexcept = 0;
    [[nodiscard]] virtual float dutyPercent() const noexcept = 0;
};
