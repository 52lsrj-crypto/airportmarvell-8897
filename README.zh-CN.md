<p align="center"><img src="Assets/Marvell8897.svg" width="160" alt="Marvell 88W8897"></p>

<h1 align="center">AirportMarvell</h1>
<p align="center"><b>通过 macOS 原生 Wi-Fi 菜单使用 Marvell AVASTAR 88W8897。</b><br>
Surface Pro 4 · macOS 12–26 · x86_64</p>

<p align="center">
  <a href="release/RELEASE_NOTES.md"><img src="https://img.shields.io/badge/version-V1.1.0-176ca3" alt="V1.1.0"></a>
  <img src="https://img.shields.io/badge/PCIe-11ab%3A2b38-146c66" alt="PCIe 11ab:2b38">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--2.0--only-43536a" alt="GPL-2.0-only"></a>
</p>

<p align="center"><a href="README.md">English</a></p>

---

[V1.1.0](release/RELEASE_NOTES.md) 按系统区间分别提供构建：macOS 12、13、14.0、14.4、15.2 和 26。只安装与你的 Darwin 区间对应的包。

| 系统 | Darwin 区间 | 状态 |
|---|---|---|
| macOS 12 Monterey | 21.0.0–21.99.99 | V1.0.0 已在 Surface Pro 4 实测；V1.1.0 与其逐槽一致 |
| macOS 13 Ventura | 22.0.0–22.99.99 | 仅构建与离线校验 |
| macOS 14.0–14.3 Sonoma | 23.0.0–23.3.99 | 仅构建与离线校验 |
| macOS 14.4+ Sonoma | 23.4.0–23.99.99 | 仅构建与离线校验 |
| macOS 15.2+ Sequoia | 24.2.0–24.99.99 | 仅构建与离线校验 |
| macOS 26 Tahoe | 25.0.0–25.99.99 | 已构建，并按槽比对过 macOS 26 运行期内核集合 |

## Surface Pro 4 实测

V1.0.0 已通过 OpenCore 1.0.8 在 macOS Monterey 12.7.6 上启动。两个 WPA2 网络均使用 CCMP。

| 测试 | 结果 |
|---|---|
| WPA2 个人网 | DHCP 获取地址成功，网关可达。 |
| 切换至 WPA2 企业网 | 通过 CoreWLAN 加入已保存的企业网，802.1X 认证、密钥安装和 DHCP 均成功。绑定 Wi-Fi 的 5 次 HTTPS 请求均返回 HTTP 200，网关未回应 ping。 |
| 单流传输 | 下载和上传各 32 MiB，分别为 68.39 Mbps 和 217.07 Mbps。 |
| 六路并发下载 | 60 秒内完成全部 333 次下载，每次 4 MiB，合计平均速率 186.23 Mbps。未触发 TX Block Ack 保护。 |
| 负载下扫描 | 3 次请求均返回缓存的网络列表，流量回落后固件恢复扫描。 |

开关 Wi-Fi 时有一次断开连接的命令响应迟到，驱动已自动恢复。本构建尚未验证睡眠唤醒和长期稳定性。

不支持 WPA3-SAE、强制 PMF 和 TKIP 组密钥。

## 支持的网卡

| 设备 | 网卡 | PCI ID | HAL / 固件 |
|---|---|---|---|
| Surface Pro 4 | AVASTAR 88W8897 | `11ab:2b38` | `hal_mw8897` / `pcie8897_uapsta.bin` |

## 安装

独立驱动标识为 `com.xiufeng-dev.AirportMarvell`，只匹配 `11ab:2b38`。从旧 Marvell 移植版升级时，替换它的 `AirportItlwm.kext` 启动项和可执行路径。请保留真正用于 Intel 网卡的独立驱动。早期构建与两个 Intel v2.2.0 驱动分别通过了两种注入顺序的离线预链接检查，双卡运行尚未验证。

1. 解压[发行说明](release/RELEASE_NOTES.md)中对应你系统的压缩包，备份可启动 EFI，保留恢复网络。按旧包回滚说明移除 AuxKC 安装。
2. 将 `AirportMarvell.kext` 放入 `EFI/OC/Kexts`，在 **Kernel → Add** 仅启用一份，填写 `Contents/MacOS/AirportMarvell`、`Contents/Info.plist` 和包内 `README.txt` 标明的 `MinKernel` / `MaxKernel` 区间，停用冲突驱动。
3. 用同版 `ocvalidate` 验证后重启。若启动失败，从备用 EFI 启动并还原驱动和配置。

每条启动项只保留一个包。14 和 15 档依赖 `IO80211Family` 与 `IOSkywalkFamily`，12 和 13 档依赖 `IO80211FamilyLegacy`，同一系统混用无法加载。

## 接续互通

暂不支持 AWDL、隔空投送和接力。

## 反馈问题

[提交问题](https://github.com/Xiufeng-dev/AirportMarvell/issues)时请附设备型号、系统和驱动版本及复现步骤。日志请移除网络名、地址、用户名和凭据。

## 编译

准备 Xcode 26.6、[macOS 12/13 用 itlwm v2.2.0、macOS 14/15/26 用 laobamac/itlwm，以及 MacKernelSDK](BUILD_INFO.md)。用 `AM_TARGET` 选择构建目标。脚本会在新目录构建并验证 HAL 布局和压缩包。Xcode 14.2 仍可从 V1.0.0 标签复现该版本。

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

## 来源

- [OpenIntelWireless/itlwm v2.2.0](https://github.com/OpenIntelWireless/itlwm/tree/v2.2.0) · IO80211Controller / itl80211
- [Linux mwifiex](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/marvell/mwifiex) · 固件协议与数据路径参考

## 致谢

- Eric Chan（[Ersiter](https://github.com/Ersiter)，[Eric-AirportItlwm](https://github.com/Ersiter/Eric-AirportItlwm)）· macOS 接口指导与开发方向

## 许可

项目代码采用 [GPL-2.0-only](LICENSE)，保留上游声明。[Marvell 固件条款](THIRD_PARTY_NOTICES.md)仅允许以二进制形式再分发，限用于 Marvell 芯片。
