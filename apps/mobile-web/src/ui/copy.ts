export const languages = ['ja', 'en', 'zh-CN'] as const;
export type Language = typeof languages[number];

export const copy = {
  sampleTitle: { ja: "カメラ不要の合成モーション", en: "Camera-free synthetic motion", "zh-CN": "无需摄像头的合成动作" },
  samplePlay: { ja: "サンプルを再生", en: "Play motion sample", "zh-CN": "播放动作示例" },
  samplePause: { ja: "サンプルを一時停止", en: "Pause motion sample", "zh-CN": "暂停动作示例" },
  desktopSetup: { ja: "デスクトップのセットアップ（英語）", en: "Desktop setup", "zh-CN": "桌面端设置（英文）" },
  pageTitle: { ja: "ローカル姿勢カメラ", en: "Local pose camera", "zh-CN": "本地姿态摄像头" },
  language: { ja: "言語", en: "Language", "zh-CN": "语言" },
  confirmation: { ja: "PCと照合する6桁の番号", en: "Six-digit code to match on the PC", "zh-CN": "用于与电脑核对的六位数字" },
  preview: { ja: "端末内のカメラプレビュー", en: "On-device camera preview", "zh-CN": "设备上的摄像头预览" },
  details: { ja: "詳細", en: "Details", "zh-CN": "详情" },
  steps: { ja: "撮影までの手順", en: "Capture setup steps", "zh-CN": "拍摄设置步骤" },
  scanStep: { ja: "①PCのQRを読み取る", en: "① Scan the PC's QR code", "zh-CN": "① 扫描电脑上的二维码" },
  confirmStep: { ja: "②番号を確認", en: "② Verify the code", "zh-CN": "② 核对数字" },
  startStep: { ja: "③撮影開始", en: "③ Start capture", "zh-CN": "③ 开始拍摄" },
  destination: { ja: "送信先:", en: "Destination:", "zh-CN": "发送至：" },
  hands: { ja: "指も送る（近くで撮影向け）", en: "Include fingers (for close-up capture)", "zh-CN": "同时发送手指数据（适合近距离拍摄）" },
  cameraLimits: { ja: "手ぶれ補正・自動レンズ切替の停止は未確認。撮影条件を変えたら再校正してください。画面ロック・バックグラウンドでの連続撮影は保証されません。", en: "Disabling stabilization and automatic lens switching has not been verified. Recalibrate if capture conditions change. Capture may stop when the screen locks or the app goes into the background.", "zh-CN": "尚未确认能否关闭防抖和自动镜头切换。拍摄条件变化后请重新校准。锁屏或切到后台时，拍摄可能中断。" },
  privacy: { ja: "映像は端末内で処理し、関節・校正点を認証済みPCへ暗号化送信します。録画・音声取得はありません。", en: "Video is processed on this device. Only joints and calibration points are encrypted and sent to the authenticated PC. No video is recorded and no audio is captured.", "zh-CN": "视频在本设备上处理。仅将关节和校准点数据加密发送至已验证的电脑。不会录制视频或采集音频。" },
  relay: { ja: "接続準備だけ公開リレーを経由します（内容は暗号化。時刻・サイズ・接続元IPは見えます）。映像・関節・校正点はリレーへ送りません。通信経路の監査は未実施です。", en: "A public relay is used only to set up the connection. Contents are encrypted, while timing, size and source IP are visible. The relay receives no video, joints or calibration points. The network path has not been audited.", "zh-CN": "仅在建立连接时使用公共中继。内容已加密，但时间、大小和来源 IP 可见。中继不会收到视频、关节或校准点数据。通信路径尚未经过审计。" },
  vrchat: { ja: "VRChatへ渡した姿勢はVRChatの通信対象です。実機精度は未検証です。", en: "Pose data passed to VRChat is subject to VRChat's network handling. Accuracy on real devices has not been verified.", "zh-CN": "传给 VRChat 的姿态数据由 VRChat 处理和传输。实际设备上的精度尚未验证。" },
  framingLimit: { ja: "全身判定は目安です。頭部は判定対象外です。", en: "Full-body framing is approximate and does not check the head.", "zh-CN": "全身入镜提示仅供参考，检测范围不包括头部。" },
  forget: { ja: "端末を忘れる・再ペアリング", en: "Forget device and pair again", "zh-CN": "忘记设备并重新配对" },
  unpaired: { ja: "未ペアリング", en: "Not paired", "zh-CN": "尚未配对" },
  qrInstructions: { ja: "PCでデスクトップアプリを起動し、「カメラを追加」→「招待を開く・QRを表示」を選びます。同じLANにつないだスマホでQRを読み取り、リンクを開いてください。", en: "Open the desktop app on your PC. Select “Add cameras” → “Open invite or show QR”. Connect your phone to the same local network, then scan the QR code with your phone camera and open the link.", "zh-CN": "在电脑上打开桌面应用，选择“添加相机”→“打开邀请或显示二维码”。将手机连到同一局域网，用手机摄像头扫描二维码并打开链接。" },
  showInstructions: { ja: "QRを読み取る手順を確認", en: "View QR setup instructions", "zh-CN": "查看二维码配对步骤" },
  calibrating: { ja: "校正中", en: "Calibrating", "zh-CN": "正在校准" },
  starting: { ja: "撮影を準備しています", en: "Preparing capture", "zh-CN": "正在准备拍摄" },
  capturing: { ja: "撮影中", en: "Capturing", "zh-CN": "正在拍摄" },
  boardGuidance: { ja: "印刷したボード全体を映し、PCの案内に従ってください。", en: "Keep the entire printed board in view and follow the instructions on your PC.", "zh-CN": "将整张打印的校准板置于画面中，并按照电脑上的提示操作。" },
  captureGuidance: { ja: "端末を固定して、全身が映る位置に設置してください。", en: "Secure the phone where it can see your entire body.", "zh-CN": "固定手机，并确保全身入镜。" },
  stop: { ja: "停止", en: "Stop", "zh-CN": "停止" },
  checkConnection: { ja: "接続・撮影を確認してください", en: "Check the connection and camera", "zh-CN": "请检查连接和摄像头" },
  retryGuidance: { ja: "PCの起動と同じLANへの接続を確認してください。解決しない場合はPCで新しいQRを発行してください。", en: "Check that the PC is running and both devices are on the same local network. If the problem persists, generate a new QR code on the PC.", "zh-CN": "确认电脑已启动且两台设备在同一局域网内。如果问题仍然存在，请在电脑上生成新的二维码。" },
  retryCapture: { ja: "撮影を再試行", en: "Retry capture", "zh-CN": "重试拍摄" },
  retryConnection: { ja: "接続を再試行", en: "Retry connection", "zh-CN": "重试连接" },
  ready: { ja: "接続済み", en: "Connected", "zh-CN": "已连接" },
  readyGuidance: { ja: "準備ができたら撮影を開始してください。カメラの許可が必要です。", en: "Start capture when ready. Camera permission is required.", "zh-CN": "准备就绪后开始拍摄。需要授予摄像头权限。" },
  start: { ja: "撮影開始", en: "Start capture", "zh-CN": "开始拍摄" },
  verify: { ja: "番号を確認", en: "Verify the code", "zh-CN": "核对数字" },
  verifyGuidance: { ja: "PCに同じ番号が出ていたらPCで承認してください。違う番号なら承認せず、新しいQRを開いてください。", en: "Approve on the PC if it shows the same code. If the codes differ, open a new QR code without approving.", "zh-CN": "如果电脑显示相同的数字，请在电脑上确认。如果数字不同，请不要确认，改为打开新的二维码。" },
  waitingApproval: { ja: "PCでの承認を待っています", en: "Waiting for approval on the PC", "zh-CN": "等待在电脑上确认" },
  reconnecting: { ja: "再接続中", en: "Reconnecting", "zh-CN": "正在重新连接" },
  connecting: { ja: "接続中", en: "Connecting", "zh-CN": "正在连接" },
  connectingGuidance: { ja: "PCを起動し、同じLANに接続してください。接続できない場合は「詳細」の接続状態を確認してください。", en: "Start the PC and connect to the same local network. If you cannot connect, check the connection status under Details.", "zh-CN": "启动电脑并连接到同一局域网。如果无法连接，请在“详情”中查看连接状态。" },
  waitingConnection: { ja: "PCへの接続を待っています", en: "Waiting for the PC connection", "zh-CN": "正在等待连接电脑" },
  stopped: { ja: "撮影停止中", en: "Capture stopped", "zh-CN": "拍摄已停止" },
  cornersOnly: { ja: "校正中（ボードの角点のみ送信）", en: "Calibrating (sending board corners only)", "zh-CN": "正在校准（仅发送校准板角点）" },
  lanVideo: { ja: "映像を承認済みPCへLAN送信中", en: "Sending video over the LAN to the approved PC", "zh-CN": "正在通过局域网向已授权的电脑发送视频" },
  jointsOnly: { ja: "映像はこの端末内だけ（関節のみ送信）", en: "Video stays on this device (sending joints only)", "zh-CN": "视频保留在本设备上（仅发送关节数据）" },
  noPerson: { ja: "人物が見つかりません", en: "No person detected", "zh-CN": "未检测到人物" },
  feetMissing: { ja: "足が映っていません。カメラを離すか下に向けてください", en: "Feet are out of view. Move the camera back or tilt it down.", "zh-CN": "双脚未入镜。请将摄像头移远或向下倾斜。" },
  fullBodyNeeded: { ja: "全身を画面に入れてください", en: "Keep your entire body in view", "zh-CN": "请让全身入镜" },
  fullBodyVisible: { ja: "全身が映っています", en: "Full body in view", "zh-CN": "全身已入镜" },
  boardDefault: { ja: "ボード全体を映してください。", en: "Keep the entire board in view.", "zh-CN": "请将整张校准板置于画面中。" },
  invitedPc: { ja: "招待で指定したPC（確認待ち）", en: "PC from the invite (awaiting confirmation)", "zh-CN": "邀请指定的电脑（等待确认）" },
  approvedWaiting: { ja: "承認済みPC（再接続待ち）", en: "Approved PC (awaiting reconnection)", "zh-CN": "已授权的电脑（等待重新连接）" },
  approvedPc: { ja: "承認済みPC（LAN・暗号化）", en: "Approved PC (encrypted over LAN)", "zh-CN": "已授权的电脑（局域网加密连接）" },
  pcDisconnected: { ja: "PCとの接続が終了しました。", en: "The PC connection ended.", "zh-CN": "与电脑的连接已断开。" },
  pcWaiting: { ja: "PCとの接続待ち（送信停止）", en: "Waiting for the PC (sending paused)", "zh-CN": "等待连接电脑（已暂停发送）" },
  captureSettings: { ja: "実撮影設定:", en: "Actual capture settings:", "zh-CN": "实际拍摄设置：" },
  inference: { ja: "推論:", en: "Inference:", "zh-CN": "推理：" },
  unknownFps: { ja: "fps非提供", en: "fps unavailable", "zh-CN": "帧率未知" },
  captureLimits: { ja: "撮影制約:", en: "Capture limitations:", "zh-CN": "拍摄限制：" },
  checkCalibration: { ja: "。校正条件と幾何整合性の確認が必要です。", en: ". Check calibration conditions and geometric alignment.", "zh-CN": "。请检查校准条件和几何一致性。" },
  controlsLocked: { ja: "フォーカス・露出・ホワイトバランス固定済み", en: "Focus, exposure and white balance locked", "zh-CN": "对焦、曝光和白平衡已锁定" },
  retryCamera: { ja: "カメラの許可とPC接続を確認して再試行してください。", en: "Check camera permissions and the PC connection, then try again.", "zh-CN": "请检查摄像头权限及电脑连接，然后重试。" },
  startFailed: { ja: "撮影できません。カメラの許可とモデルの読み込みを確認してください。", en: "Could not start capture. Check camera permissions and make sure the model loaded.", "zh-CN": "无法开始拍摄。请检查摄像头权限并确认模型已加载。" },
  confirmForget: { ja: "鍵とPCへの接続記録を削除しますか？再接続には新しいQRとPCの承認が必要です。", en: "Delete this device's keys and PC connection record? Reconnecting requires a new QR code and approval on the PC.", "zh-CN": "要删除此设备的密钥和电脑连接记录吗？重新连接需要新的二维码并在电脑上确认。" },
  forgotten: { ja: "端末鍵を削除しました。PC側でも旧端末を削除し、新しいQRを開いてください。", en: "Device keys deleted. Remove the old device on the PC and open a new QR code.", "zh-CN": "设备密钥已删除。请在电脑上移除旧设备并打开新的二维码。" },
  forgetFailed: { ja: "端末鍵を削除できませんでした。ブラウザのサイトデータを確認してください。", en: "Could not delete the device keys. Check the browser's site data.", "zh-CN": "无法删除设备密钥。请检查浏览器的网站数据。" },
  httpsRequired: { ja: "この端末にはHTTPS配信が必要です。", en: "This device requires an HTTPS connection.", "zh-CN": "此设备需要 HTTPS 连接。" },
  invalidInvite: { ja: "招待リンクが不正です。PCで新しいQRを発行してください。", en: "The invite link is invalid. Generate a new QR code on the PC.", "zh-CN": "邀请链接无效。请在电脑上生成新的二维码。" },
  pairAgain: { ja: "再ペアリングが必要です", en: "Pairing is required again", "zh-CN": "需要重新配对" },
  setupFailed: { ja: "初期設定に失敗しました。PC側の受付・承認を確認し、新しいQRを開いてください。", en: "Setup failed. Check pairing and approval on the PC, then open a new QR code.", "zh-CN": "设置失败。请检查电脑端的配对和授权状态，然后打开新的二维码。" },
  boardPreparing: { ja: "ボード検出を準備中", en: "Preparing board detection", "zh-CN": "正在准备校准板检测" },
  boardDetectorFailed: { ja: "校正検出器を起動できません。", en: "Could not start calibration detection.", "zh-CN": "无法启动校准检测。" },
  invalidCalibration: { ja: "校正指示が不正です。", en: "Invalid calibration instructions.", "zh-CN": "校准指令无效。" },
  pageHidden: { ja: "画面が非表示になったため停止しました。", en: "Capture stopped because the page became hidden.", "zh-CN": "页面已隐藏，拍摄已停止。" },
  pageClosed: { ja: "ページを閉じました。", en: "The page was closed.", "zh-CN": "页面已关闭。" },
  capturePreparing: { ja: "撮影準備中", en: "Preparing capture", "zh-CN": "正在准备拍摄" },
  cameraInterrupted: { ja: "カメラ映像が中断されました。", en: "The camera feed was interrupted.", "zh-CN": "摄像头画面已中断。" },
  cameraEnded: { ja: "カメラが終了しました。", en: "The camera stopped.", "zh-CN": "摄像头已停止。" },
  cameraPreparing: { ja: "カメラと端末内推論を準備中", en: "Preparing the camera and on-device inference", "zh-CN": "正在准备摄像头和设备端推理" },
  inferencePreparing: { ja: "端末内推論を準備中", en: "Preparing on-device inference", "zh-CN": "正在准备设备端推理" },
  frameStopped: { ja: "フレーム停止を検出しました。", en: "The camera stopped delivering frames.", "zh-CN": "摄像头已停止输出画面。" },
  wakeLockUnavailable: { ja: "画面点灯の維持は利用できません。画面ロックや背景での撮影は保証されません。", en: "Could not keep the screen awake. Capture may stop when the screen locks or the app goes into the background.", "zh-CN": "无法保持屏幕常亮。锁屏或切到后台时，拍摄可能中断。" },
  captureFailed: { ja: "撮影を開始できません。カメラ権限・ローカルモデル・WASMを確認してください。", en: "Could not start capture. Check camera permissions, the local model and WebAssembly.", "zh-CN": "无法开始拍摄。请检查摄像头权限、本地模型和 WebAssembly。" },
  handsUnavailable: { ja: "指検出は利用不可。身体の撮影は続けます。", en: "Finger detection is unavailable. Body capture will continue.", "zh-CN": "无法检测手指。身体捕捉将继续。" },
  inferenceRetry: { ja: "推論経路を再確認しています。連続失敗時は停止して再開してください。", en: "Checking the inference pipeline. If it keeps failing, stop and restart capture.", "zh-CN": "正在检查推理流程。如果持续失败，请停止并重新开始拍摄。" },
  inferenceFailed: { ja: "推論エラーのため停止しました。", en: "Capture stopped due to an inference error.", "zh-CN": "推理出错，拍摄已停止。" },
  noFocusLock: { ja: "フォーカス固定不可", en: "Cannot lock focus", "zh-CN": "无法锁定对焦" },
  noExposureLock: { ja: "露出固定不可", en: "Cannot lock exposure", "zh-CN": "无法锁定曝光" },
  noWhiteBalanceLock: { ja: "ホワイトバランス固定不可", en: "Cannot lock white balance", "zh-CN": "无法锁定白平衡" },
  signaling: { ja: "シグナリング接続中", en: "Connecting to the signaling service", "zh-CN": "正在连接信令服务" },
  lookingForPc: { ja: "PCを探しています", en: "Looking for the PC", "zh-CN": "正在查找电脑" },
  unsafeSwitch: { ja: "失敗: 接続を安全に切り替えられません。ページを開き直してください", en: "Could not safely switch connections. Reopen the page.", "zh-CN": "无法安全切换连接。请重新打开页面。" },
  pcRetry: { ja: "失敗: PCへ接続できません。同じLANで再試行中", en: "Could not connect to the PC. Retrying on the local network.", "zh-CN": "无法连接电脑。正在局域网内重试。" },
  pairing: { ja: "ペアリング中", en: "Pairing", "zh-CN": "正在配对" },
  encrypted: { ja: "接続済み（暗号化）", en: "Connected (encrypted)", "zh-CN": "已连接（加密）" },
  stoppedByPc: { ja: "PCから停止されました", en: "Stopped by the PC", "zh-CN": "电脑已停止连接" },
  queueLimit: { ja: "受信キュー上限", en: "Receive queue limit reached", "zh-CN": "接收队列已满" },
  authError: { ja: "認証またはプロトコルエラー", en: "Authentication or protocol error", "zh-CN": "身份验证或协议错误" },
  saveConnectionFailed: { ja: "接続情報を保存できません", en: "Could not save connection information", "zh-CN": "无法保存连接信息" },
  controlQueueLimit: { ja: "制御キュー上限", en: "Control queue limit reached", "zh-CN": "控制队列已满" },
  linkClosed: { ja: "接続が終了しました", en: "Connection closed", "zh-CN": "连接已关闭" },
  linkProtocol: { ja: "通信プロトコルエラー", en: "Connection protocol error", "zh-CN": "连接协议错误" },
  linkAuthentication: { ja: "認証エラー", en: "Authentication failed", "zh-CN": "身份验证失败" },
  linkExpired: { ja: "接続の有効期限が切れました", en: "Connection expired", "zh-CN": "连接已过期" },
  linkRevoked: { ja: "PCで承認が取り消されました", en: "Approval was revoked on the PC", "zh-CN": "电脑端已撤销授权" },
  linkRejected: { ja: "PCで接続が拒否されました", en: "Connection was rejected on the PC", "zh-CN": "电脑端已拒绝连接" },
  failurePrefix: { ja: "失敗: ", en: "Failed: ", "zh-CN": "失败：" },
  workerInference: { ja: "端末内推論: Worker / ", en: "On-device inference: worker / ", "zh-CN": "设备端推理：后台线程 /" },
  workerUnsupported: { ja: "Worker転送非対応: メインスレッドで最大5fps / ", en: "Worker transfer unavailable: using the main thread at up to 5 fps / ", "zh-CN": "不支持向后台线程传输数据：主线程最高 5 帧/秒 /" },
  workerSlow: { ja: "。操作が遅くなる場合があります。", en: ". The interface may respond more slowly.", "zh-CN": "。界面响应可能变慢。" },
  handsWarning: { ja: "指検出を利用できません。身体の撮影は続けます。", en: "Finger detection is unavailable. Body capture will continue.", "zh-CN": "无法检测手指。身体捕捉将继续。" },
  tilt: { ja: "ボードを少し傾けてください", en: "Tilt the board slightly", "zh-CN": "请稍微倾斜校准板" },
  edges: { ja: "ボードを画面の端へ動かしてください", en: "Move the board toward the edge of the frame", "zh-CN": "请将校准板移向画面边缘" },
  closer: { ja: "ボードを少し近づけてください", en: "Move the board slightly closer", "zh-CN": "请将校准板稍微移近" },
  farther: { ja: "ボードを少し離してください", en: "Move the board slightly farther away", "zh-CN": "请将校准板稍微移远" },
  holdStill: { ja: "ボードを静止させてください", en: "Hold the board still", "zh-CN": "请保持校准板不动" },
  showBoard: { ja: "ボード全体をカメラに見せてください", en: "Show the entire board to the camera", "zh-CN": "请将整张校准板置于镜头前" },
  moreViews: { ja: "位置と傾きを変えてください", en: "Change the position and tilt", "zh-CN": "请改变位置和倾斜角度" },
  calibrationDone: { ja: "校正が完了しました", en: "Calibration complete", "zh-CN": "校准已完成" },
  intrinsics: { ja: "内部校正", en: "Camera calibration", "zh-CN": "相机内参校准" },
  world: { ja: "配置校正", en: "Placement calibration", "zh-CN": "位置校准" },
  fitting: { ja: "計算中", en: "Calculating", "zh-CN": "正在计算" },
  done: { ja: "完了", en: "Complete", "zh-CN": "完成" },
  failed: { ja: "失敗", en: "Failed", "zh-CN": "失败" },
  coverage: { ja: "カバー率", en: "Coverage", "zh-CN": "覆盖率" },
  moveBoard: { ja: "PCの案内に従ってボードを動かしてください", en: "Move the board as instructed on the PC", "zh-CN": "请按照电脑提示移动校准板" },
} satisfies Record<string, Record<Language, string>>;
export type CopyKey = keyof typeof copy;

export function detectLanguage(preferences: readonly string[] = []): Language {
  for (const preference of preferences) {
    const base = preference.toLowerCase().split('-')[0];
    if (base === 'ja' || base === 'en') return base;
    if (base === 'zh') return 'zh-CN';
  }
  return 'ja';
}

// Capture and connection callbacks also use these messages for their existing
// status checks. Translate at display time so changing language keeps live state.
const byJapanese = new Map(Object.values(copy).map(message => [message.ja, message]));

export function localize(message: string, language: Language): string {
  const exact = byJapanese.get(message);
  if (exact) return exact[language];
  for (const prefix of [copy.failurePrefix, copy.workerInference, copy.workerUnsupported]) {
    if (message.startsWith(prefix.ja)) {
      const rest = message.slice(prefix.ja.length);
      if (prefix === copy.workerUnsupported && rest.endsWith(copy.workerSlow.ja)) {
        return prefix[language] + rest.slice(0, -copy.workerSlow.ja.length) + copy.workerSlow[language];
      }
      return prefix[language] + (byJapanese.get(rest)?.[language] ?? rest);
    }
  }
  return message;
}
