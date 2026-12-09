# tc-mocap

[English README](README.md) · [日本語 README](README.ja.md)

## 选择体验方式

- **浏览器示例。** [在浏览器中试用动作示例](https://tik-choco.github.io/tc-mocap/)。无需摄像头、安装 Rust 或检出仓库。
- **Windows 应用。** [下载桌面应用](#下载-windows-应用)。无需安装 Rust 或检出仓库。
- **本地演示。** 检出仓库并安装 `rust-toolchain.toml` 指定的 Rust 工具链，然后[启动本地演示](#启动本地演示)。依赖未缓存时需要联网下载。无需摄像头、VR 头显或外部接收程序。
- **实机摄像头追踪。** 使用 USB 摄像头或手机以及指定的 Rust 工具链，按[入门](#入门)中的步骤设置。初期目标是在 Windows 11 x64 上使用 Quest 3 游玩 VRChat。此方案仍处于实验阶段，尚未完成实机验收。

### 下载 Windows 应用

1. 从 [GitHub Releases](https://github.com/tik-choco/tc-mocap/releases) 下载 `tc-mocap-v<version>-windows-x64.zip`，并完整解压。
2. 运行 `tc-mocap.exe`。首次运行时，设置页面会在浏览器中打开。之后请访问 `Admin:` 后显示的本地网址，或使用 `--open` 启动。使用期间请勿关闭控制台窗口。
3. 继续[添加摄像头](#入门)。如需在没有摄像头的情况下试用，请运行 `.\tc-mocap.exe --demo --open`。

应用面向 Windows 11 x64，未经代码签名，因此 Windows 可能显示 SmartScreen 警告。校验和见发布页面中的 `SHA256SUMS.txt`。
压缩包不含 USB 摄像头所需的模型和运行时文件，应用会在首次运行时下载（[使用条款](models/README.md)）。可能还需要安装 Microsoft Visual C++ 可再发行程序包（x64）。

### 启动本地演示

安装 `rust-toolchain.toml` 指定的 Rust 工具链，然后在仓库根目录运行以下命令。

**缺少依赖时：** 联网运行一次以下命令，缓存锁文件指定的 Cargo 依赖。

```sh
cargo fetch --locked
```

**依赖已缓存时：** 跳过下载步骤。缓存就绪后，离线启动演示：

```sh
cargo demo
```

设置页面会在浏览器中打开。在语言选择器中选择**简体中文**，再选择**启动动作预览**，
即可看到合成骨架动起来。如果页面未自动打开，请访问终端里 `Admin:` 后显示的本地网址。
无需摄像头、VR 头显或外部接收程序。

要用自己的摄像头进行追踪，请退出演示，按[入门](#入门)中的步骤添加并校准摄像头。
连接 VRChat 时选择 **VRChat OSC**，连接兼容 VMC 的接收程序时选择 **VMC**。

## 概览

使用摄像头为 VR 提供全身追踪，初期面向在 Windows 11 x64 上使用 Quest 3 游玩 VRChat 的用户。
USB 摄像头和手机浏览器估算人体关键点，电脑将这些数据合成为腰部和双脚追踪器的姿态，并通过 OSC 发送给 VRChat。

> **当前状态为实验阶段，尚未完成实机验收。**
> 自动测试使用合成数据，以及本地或模拟的通信对端。实际摄像头、手机、公开 Nostr 中继、
> 局域网 WebRTC、与 VRChat 同时运行时的 GPU 性能，以及 Quest 和 VRChat 的兼容性均有待测试。
> 合成数据测试的结果不代表实际精度或延迟。

## 输出

使用 VR 时可通过 VRChat OSC 输出。不使用 VR 时，可在追踪步骤中启用 VMC。两者可同时运行。
VMC 默认发送至 `127.0.0.1:39539`，在 `--demo` 模式下也可使用，并会发送部分或推断出的骨骼姿态。
默认省略未观测到的部位。启用「見えない部位を直立に戻す」后，这些部位会在 2 秒后逐渐恢复为直立姿态。
每次启动时都需要批准私有局域网中的目标地址。请在接收端使用基于标准化 T 姿势的重定向。
实际接收端的兼容性尚未验证，请参阅 [VMC 兼容性](crates/vmc-out/README.md)。

### SteamVR 模式（实验性）

构建以下两个包，使 `driver_tc_mocap.dll` 与 `tc-mocap.exe` 位于同一个发布目录中。

```powershell
cargo build -p mocap-desktop -p mocap-steamvr-driver --release --locked
```

进入 **設定 → 追跡 → SteamVR**，启用 **SteamVRで使う（実験的）**，点击 **ドライバーを登録**，
然后重启 SteamVR。使用头显和两个控制器进行校准。此模式会停用发往 VRChat 的 OSC 追踪器输出。
实机运行尚未验证。参阅 [SteamVR 规格](specs/steamvr.md)。

## 入门

需要 Windows 11 x64 和 `rust-toolchain.toml` 指定版本的 Rust。
开发 PWA 或使用可选的离线安装程序时，需要 Node.js 24 或更高版本。
初次使用时，请固定摄像头，让一人在空旷、照明充足的区域内操作。
手机和电脑必须连接到同一个局域网。访问公开 PWA 和使用 Nostr 信令需要互联网连接。

在仓库根目录查看[模型与运行时的使用条款](models/README.md)，然后运行以下命令。

```powershell
cargo build -p mocap-desktop --release --locked --offline --target-dir target/build
.\target\build\release\tc-mocap.exe --open
```

如果已安装 `just`，也可以用 `just release` 构建桌面应用，或用 `just run-release` 构建并启动。
`just build` 和 `just run` 使用调试配置。将应用参数放在命令名之后，例如 `just run-release --no-open`。
参数由执行命令的 shell 解析。路径含有空格时，请保留内层引号，例如在 PowerShell 中使用
`just run --data-dir "'target/local data'" --print-config`。
这些命令使用 Cargo 的默认输出目录（通常为 `target`，也可用 `CARGO_TARGET_DIR` 指定）。
设置 `CARGO_NET_OFFLINE=true` 可在构建时禁用依赖下载。

应用启动时会在后台核对 USB 摄像头所需的模型和运行时文件的预设大小及 SHA-256 哈希，
并下载缺失或损坏的文件。无需手动安装模型或点击确认。管理界面会显示下载进度，失败后可重试。
下载独立于采集和 OSC 输出。添加 `--no-download` 可禁用联网下载，已安装的资源仍可使用。
此选项会保存为 `auto_download_models: false`。如需重新启用下载，请在 `config.json` 中将其改回 `true`。
已有离线归档时，运行 `node scripts/install-usb-models.mjs --from <archive-dir>` 安装。
资源和设置默认保存在 `%LOCALAPPDATA%\tc-mocap`。要更改位置，请在安装程序和应用中都指定 `--data-dir <dir>`。
`tc-mocap --print-config` 用于查看设置，`--no-open` 可禁止自动打开浏览器。离线构建需要预先下载 Rust 依赖。

在电脑上打开应用输出的管理网址（默认为 `http://127.0.0.1:8787/`）。界面为日语，按以下步骤操作。

1. **カメラを追加（添加摄像头）。** 刷新 USB 设备列表，选择受支持的模式并开始采集。
   要添加手机，请选择 **招待を開く・QRを表示**，扫描二维码，核对两个屏幕上的六位 SAS 验证码，然后在电脑上批准。
   在手机上手动开启摄像头，并保持页面可见。邀请有效期为 120 秒，只能使用一次。
2. **VRで校正（在 VR 中校准）。** 无需打印校准板。在 VRChat 中启用 OSC 和
   **Allow Sending Head and Wrist VR Tracking OSC Data**，然后确认头部和手腕数据正在更新。
   戴上头显，对正在采集的摄像头一起开始校准。按照提示在画面中移动双手，
   在安全范围内改变距离、转动手腕，并让双耳都可见。结束采集后等待计算，
   检查结果并仅接受通过验证的结果。摄像头会直接校准到 VR 空间，无需另行对齐校准板与 VR 空间。
   此实验性方法及其阈值尚未在实机上验证。单摄像头结果的可信度较低，双摄像头结果没有用留出的摄像头验证。
   OSC 输出所需的 VR 空间和地面检查至少需要两台摄像头。
3. **トラッキング（追踪）。** 站立不动，让至少两台摄像头都能看到双脚，等待地面和 VR 空间检查完成。
   如果自动检测地面失败，请输入在 VR 坐标系中实测的地面高度。手动输入仍需通过 VR 空间检查。
   确认摄像头、时钟、追踪器和 OSC 状态，若输出已停止则重新启用。另行执行 VRChat 的 **Calibrate FBT**。
   移动摄像头、重新居中或更改活动空间后，请重新校准。恢复已保存的配置后，需要重新通过 VR 空间检查才会输出。
   **緊急停止（紧急停止）** 会停止电脑端采集和 OSC 输出。手机摄像头需在各手机上单独停止。

**精度を上げる（任意）: ボードを使う** 提供可选的 ChArUco 校准流程。
保存校准板定义，以 100% 比例打印 SVG，测量方格和标记的边长，并将校准板平整固定。
当摄像头配置一致时，已接受的内参可用于改进后续的 VR 校准。
原有的地面校准板校准和接触式 VR 对齐仍可单独使用。校准板坐标系和 VR 坐标系的配置无法混合使用。
实机精度是否有所提升尚未验证，请参阅[实机测试步骤](specs/hardware-test-procedures.md#h07)。

手机端的默认网址为 `https://tik-choco.github.io/tc-mocap/`，部署状态和可访问性尚未验证。
在打开邀请之前，用 `--pwa-url <https-url>` 指定你已部署的静态 PWA。
[PWA 构建说明](apps/mobile-web/README.md#build-and-deploy)涵盖随应用打包的模型和 WASM 资源。
详细测试见[实机测试步骤](specs/hardware-test-procedures.md)。

## 隐私模型

- 手机仅使用 **mistlib WebRTC 数据通道**通信，配置为 `iceServers: []`，不使用 STUN/TURN，
  也不会回退到应用数据中继。电脑端管理界面和 API 仅监听 `127.0.0.1`，PWA 由公开的静态 HTTPS 主机提供。
- 公开 Nostr 中继和中继列表仅用于信令。每台电脑都有独立密钥，用于保护包括 SDP 和 DTLS 指纹在内的信令。
  WebRTC DTLS 保护应用数据。`mocap-link` v2 验证固定的签名密钥、一次性邀请和 SAS 批准。
  中继仍可看到通信时间、大小和路由元数据。请妥善保管邀请二维码，持有当前密钥且控制中继的一方可能攻击其他连接。
  撤销设备授权时会轮换密钥，离线设备需要新的二维码。
- 手机默认使用 `keypoints_only` 模式，视频保留在手机上。选定的人体关节（不含面部关键点）、
  时间戳、质量数据和校准角点会发送给已配对的电脑。不采集音频，默认不录像，也不发送分析数据或崩溃报告。
  模型和 WASM 随 PWA 打包，运行时无需从第三方下载模型。
- 桌面应用仅访问 `www.nuget.org`、`globalcdn.nuget.org` 和 `download.openmmlab.com`，
  下载 [models/artifacts.json](models/artifacts.json) 中指定的 HTTPS 文件。
  每个文件的重定向目标均已限定。下载请求不上传观测数据或遥测信息。
  `--no-download` 可禁用此类下载，PWA 和 Nostr 信令仍可使用。
- 数据按设计应留在局域网内。视频、关键点和校准数据不会发送给公开信令服务。
  最终的追踪器姿态会驱动虚拟形象，并由 VRChat 通过自身网络传输。操作系统、浏览器和 VRChat 的流量各自独立。
- **局域网边界尚未在实际网络上验证。** 空的 ICE 服务器列表会将发现范围限制为主机候选地址，
  但无法证明所选路径始终位于私有局域网内，尤其是在使用公网 IPv6、VPN 或多个网络接口时。
  mistlib 的路由和存储控制仍有限制，详见 [ADR 0008](specs/decisions/0008-mistlib-only-transport.md)。
  连接失败时会显示错误，且不会切换传输方式。

`node scripts/privacy-audit.mjs` 检查源码和构建产物。PWA 构建会禁用 MediaPipe 遥测，
并在预期的第三方代码发生变化时失败。静态检查和 CSP 提供防护，确认实际网络行为仍需抓包。

## 目录结构

| 路径 | 用途 |
|---|---|
| `crates/core`, `crates/protocol` | 共享接口约定、惯例和有大小限制的 Protobuf 消息 |
| `crates/capture`, `crates/capture-mf` | Windows 摄像头采集 |
| `crates/inference`, `crates/inference-ort` | 模型和动态加载的 ONNX Runtime |
| `crates/transport`, `crates/transport-mistlib`, `crates/link` | 使用预共享密钥认证的 mistlib 信令、DTLS 和签名配对 |
| `crates/local-server` | 受保护的本地回环管理 HTTP 服务器 |
| `crates/charuco`, `crates/calibration` | 校准板检测、内外参校准和 VR 对齐 |
| `crates/time-sync`, `crates/body-fusion`, `crates/camera-registry` | 时钟映射、数据融合和摄像头生命周期 |
| `crates/privacy-policy`, `crates/diagnostics`, `crates/vrchat-bridge` | 隐私策略、数值指标和 OSC/OSCQuery |
| `crates/synthetic-input`, `crates/eval` | 合成动作、故障和评估 |
| `apps/desktop`, `apps/desktop/ui`, `apps/mobile-web` | 桌面应用、管理界面和手机 PWA |
| `tools/calibration`, `models`, `specs` | 开发交叉验证、模型策略和规格 |

## 开发检查

预先准备好 npm 依赖、Rust 依赖和 PWA 模型后，运行以下命令。

```powershell
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --locked --offline --target-dir target/build -- -D warnings
cargo test --workspace --locked --offline --target-dir target/build
$env:CARGO_TARGET_DIR='target/build'
npm --prefix apps/mobile-web run typecheck
npm --prefix apps/mobile-web test
npm --prefix apps/mobile-web run build
node --test "apps/desktop/ui/test/*.test.mjs"
node apps/desktop/ui/verify-static.mjs
node --test scripts/test
node scripts/link-interop.mjs
node scripts/privacy-audit.mjs
```

## 已知限制

目前不支持 `lan_video` 和原生移动应用。单摄像头追踪是精度较低的备用方案，
自动 VR 对齐仍处于实验阶段。模型训练数据的使用条款和权重再分发条件尚未确认。
实机、公开托管、抓包审计和长时间运行测试仍待完成，详见[验收测试](specs/ACCEPTANCE.md)。

## 许可证

仓库代码采用 MPL-2.0（见 `LICENSE`）。
模型和第三方运行时有各自的条款。使用或分发前，请查看[模型说明](models/README.md)
和[依赖锁定说明](specs/p0/dependency-lock.md)。

### 无需 VR 即可试用（实验性）

启动 2 至 4 台固定摄像头，在校准方法中选择「VRなしで校正（身長を入力）」。
以厘米为单位输入身高，让所有摄像头都能拍到从双耳到脚尖的全身画面。
先站直 3 秒，然后走动并转动双臂，持续 20 至 30 秒。
接受通过验证的结果后，即可在没有 VR 的情况下查看 3D 预览或自己的 VRM 模型。
如果校准失败，请根据提示纠正问题后重试。此模式不支持单摄像头。
根据输入身高和身体比例估算的尺度、地面和实际尺寸的精度尚未在实机上验证。
双摄像头模式仅检查摄像头之间的一致性，可信度较低。
如需向 VRChat 发送数据，之后仍需提供 VR 输入，并进行接触式 VR 对齐或实验性自动 VR 对齐。

运行 `tc-mocap --demo --demo-no-vr --no-open --no-download` 可用三台合成摄像头试用校准，
且不会生成 VR 输入。演示模式同样执行常规质量检查，因此也可能无法通过。
使用已知真值的校准是单独的操作，仅用于合成演示。
