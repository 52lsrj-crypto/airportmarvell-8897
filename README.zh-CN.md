<p align="center"><img src="Assets/Marvell8897.svg" width="160" alt="Marvell 88W8897"></p>

<h1 align="center">AirportMarvell</h1>
<p align="center"><b>通过 macOS 原生 Wi-Fi 菜单使用 Marvell AVASTAR 88W8897。</b><br>
Surface Pro 4 · macOS Monterey 12.7.6 · x86_64</p>

<p align="center">
  <a href="https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0"><img src="https://img.shields.io/badge/version-V1.0.0-176ca3" alt="V1.0.0"></a>
  <img src="https://img.shields.io/badge/PCIe-11ab%3A2b38-146c66" alt="PCIe 11ab:2b38">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--2.0--only-43536a" alt="GPL-2.0-only"></a>
</p>

<p align="center"><a href="README.md">English</a></p>

---

[V1.0.0](https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0) 引入 WPA2 企业级认证和 OpenCore 安装方式，已通过全量编译及 HAL 布局检查。下表来自同一台 Surface Pro 4 在 Monterey 12.7.6 上的早期构建。

## 功能

| 功能 | 构建 | 实测 |
|---|---|---|
| WPA2 企业级 · CCMP | LINK40 | ✅ 认证、DHCP、绑定无线接口的 HTTPS 通过。网关未响应 ping。 |
| WPA2 个人级 · CCMP | fix20 | ✅ 系统密钥完成四次握手，DHCP 和 HTTP 正常。 |
| 连接中扫描 | MAIN37 | ✅ 已连接时连续三次扫描成功。 |
| 802.11ac | LINK40 | 🧪 VHT40 发送物理速率为 360 和 400 Mbps。 |
| 睡眠与唤醒 | fix19 | 🧪 一次唤醒后网络恢复，多次循环待测。 |

V1.0.0 尚待启动和持续负载验证。不支持 WPA3-SAE、强制 PMF 和 TKIP 组密钥。

## 支持的网卡

| 设备 | 网卡 | PCI ID | HAL / 固件 |
|---|---|---|---|
| Surface Pro 4 | AVASTAR 88W8897 | `11ab:2b38` | `hal_mw8897` / `pcie8897_uapsta.bin` |

## 安装

独立驱动标识为 `com.xiufeng-dev.AirportMarvell`，只匹配 `11ab:2b38`。从旧 Marvell 移植版升级时，替换它的 `AirportItlwm.kext` 启动项和可执行路径。请保留真正用于 Intel 网卡的独立驱动。与 Intel 两个 v2.2.0 驱动分别通过双向预链接检查，双卡运行尚未验证。

1. 解压 [Monterey 发行包](https://github.com/Xiufeng-dev/AirportMarvell/releases/tag/V1.0.0)，备份可启动 EFI，保留恢复网络。按旧包回滚说明移除 AuxKC 安装。
2. 将 `AirportMarvell.kext` 放入 `EFI/OC/Kexts`，在 **Kernel → Add** 仅启用一份，填写 `Contents/MacOS/AirportMarvell` 和 `Contents/Info.plist`，停用冲突驱动。
3. 用同版 `ocvalidate` 验证后重启。若启动失败，从备用 EFI 启动并还原驱动和配置。

## 接续互通

暂不支持 AWDL、隔空投送和接力。

## 反馈问题

[提交问题](https://github.com/Xiufeng-dev/AirportMarvell/issues)时请附设备型号、系统和驱动版本及复现步骤。日志请移除网络名、地址、用户名和凭据。

## 编译

准备 Xcode 14.2 和[含 MacKernelSDK 的 itlwm v2.2.0](BUILD_INFO.md)。脚本会在新目录构建并验证 HAL 布局和压缩包。

```sh
bash scripts/build.sh ~/p4-itlwm
```

## 源流

本项目复用 AirportItlwm 的原生 Wi-Fi 接口，由 Marvell 后端处理 PCIe、固件命令和 WPA2。

<details>
<summary>相关先行工作与“首个”的范围</summary>

截至 2026-12-03 的公开资料检索中，我们没有找到更早有实机记录、并通过 macOS 原生 Wi‑Fi/AirPort 接口提供 88W8897 无线功能的实现。因此，本项目的谨慎表述是：**据目前检索到的公开资料，这是首个公开记录并经实机验证、通过 macOS 原生 Wi‑Fi/AirPort 接口支持 88W8897 的实现**；不声称它是任何形态下首个 macOS 驱动。

我们也找到相关项目 [samjay22/MarvellW8897](https://github.com/samjay22/MarvellW8897)。其 README 记录了在 macOS Sequoia Recovery 中完成 WPA2 关联、DHCP 和数据传输；同时明确说明其接口为 `IOEthernetController` 形态，不会显示在原生 Wi‑Fi 菜单，完整安装系统运行也尚未验证。它是有实际进展的 88W8897 macOS 移植，但采用不同的系统集成路径。

此结论只覆盖截至上述日期可检索到的公开项目，不能排除未公开、未索引或私人实现。

</details>

## 致谢

- [OpenIntelWireless/itlwm v2.2.0](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) · IO80211Controller / itl80211
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) · 固件协议与数据路径参考

## 许可

项目代码采用 [GPL-2.0-only](LICENSE)，保留上游声明。[Marvell 固件条款](THIRD_PARTY_NOTICES.md)仅允许以二进制形式再分发，限用于 Marvell 芯片。
