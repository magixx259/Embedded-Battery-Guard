<img src=".github/cover.png" width="100%" alt="Embedded-Battery-Guard">

# Embedded Battery Guard · 电池欠压状态机

[![Host tests](https://github.com/magixx259/Embedded-Battery-Guard/actions/workflows/test.yml/badge.svg)](https://github.com/magixx259/Embedded-Battery-Guard/actions/workflows/test.yml)　[接口定义](battery_guard.h) · [状态机](battery_guard.c) · [测试用例](test_battery_guard.c)

A portable C11 state machine for voltage monitoring, fault latching and shutdown requests. Tested with synthetic inputs on a host computer.

**为什么电压回升后，系统仍然不允许启动？** 负载卸掉后，端电压可能恢复。这个模块把当前采样和已确认故障分开处理。触发锁存后，即使下一帧数据正常，也不能自动恢复使能。

## 在电脑上复现

只需要支持 C11 的 GCC。测试使用模拟时钟和内存中的输入，不访问外设。

```sh
gcc -std=c11 -Wall -Wextra -Werror battery_guard.c test_battery_guard.c -o guard-test
./guard-test
```

预期结果为 `PASS: 16 battery-guard scenario groups`。

## 读懂一次状态转换

```mermaid
flowchart LR
  W[WAIT_DATA] -->|持续有效| R[READY]
  R -->|条件丢失且无锁存| W
  W -->|默认故障路径| D[DISABLING]
  R -->|默认故障路径| D
  R -->|已配置停车且反馈可用| S[STOPPING]
  S -->|确认、超时或反馈丢失| D
  D -->|本轮失能确认或超时| C[CUT_REQUESTED]
  C -->|独立反馈确认| O[OFF_CONFIRMED]
```

图中展示常见路径。新鲜的外部断电确认也可直接进入 OFF_CONFIRMED。停车接口默认关闭。

| 问题 | 在 [测试文件](test_battery_guard.c) 中查找 |
| --- | --- |
| 总压正常能否掩盖某一节欠压？ | `test_one_cell_with_good_total` |
| 短暂波动会不会累加成持续欠压？ | `test_short_sag_and_independent_timers` |
| 上一轮失能回执能否被误用？ | `test_disable_ack_timeout_and_old_ack` |
| 毫秒计数器回绕时还能正确计时吗？ | `test_tick_wrap` |

[头文件](battery_guard.h)定义配置、采样和反馈结构。[实现](battery_guard.c)由调用方传入毫秒时间戳，每次更新返回请求标志与锁存原因。电压单位为 mV。

## 范围

这里只验证了软件状态转换。示例配置供测试使用，未验证真实电池、传感器或断电执行器。模块不驱动硬件，不能代替 BMS。开发和文档整理使用了 AI 辅助。

---

[← magixx259 · 更多嵌入式项目](https://github.com/magixx259)
