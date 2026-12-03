export interface ScreenInput {
  linked: boolean; ready: boolean; reconnecting: boolean; connection: string;
  sas: string; active: boolean; starting: boolean; calibrating: boolean; error: string;
}

/** Derive one primary action; stopping takes precedence over every error. */
export function screen(s: ScreenInput) {
  if (s.active || s.starting) return {
    kind: s.calibrating ? 'calibrating' : 'capturing', step: 3,
    title: s.calibrating ? '校正中' : s.starting ? '撮影を準備しています' : '撮影中',
    guidance: s.calibrating ? '印刷したボード全体を映し、PCの案内に従ってください。' : '端末を固定して、全身が映る位置に設置してください。',
    action: 'stop', label: '停止', disabled: false,
  } as const;
  if (s.error || /失敗|停止されました/.test(s.connection) && !/再試行中/.test(s.connection)) return {
    kind: 'error', step: s.linked ? 2 : 1, title: '接続・撮影を確認してください',
    guidance: s.error || 'PCの起動と同じLANへの接続を確認してください。解決しない場合はPCで新しいQRを発行してください。',
    action: s.ready ? 'start' : 'retry', label: s.ready ? '撮影を再試行' : '接続を再試行', disabled: false,
  } as const;
  if (s.ready) return { kind: 'ready', step: 3, title: '接続済み', guidance: '準備ができたら撮影を開始してください。カメラの許可が必要です。', action: 'start', label: '撮影開始', disabled: false } as const;
  if (s.sas) return { kind: 'sas', step: 2, title: '番号を確認', guidance: 'PCに同じ番号が出ていたらPCで承認してください。違う番号なら承認せず、新しいQRを開いてください。', action: 'wait', label: 'PCでの承認を待っています', disabled: true } as const;
  if (s.linked) return { kind: 'connecting', step: s.reconnecting ? 3 : 2, title: s.reconnecting ? '再接続中' : '接続中', guidance: 'PCを起動し、同じLANに接続してください。接続できない場合は「詳細」の接続状態を確認してください。', action: 'wait', label: 'PCへの接続を待っています', disabled: true } as const;
  return { kind: 'unpaired', step: 1, title: '未ペアリング', guidance: 'PCでデスクトップアプリを起動し、「カメラを追加」→「招待を開く・QRを表示」を選びます。PCと同じLANにスマホをつなぎ、スマホのカメラでQRを読み取ってリンクを開いてください。', action: 'instructions', label: 'QRを読み取る手順を確認', disabled: false } as const;
}
