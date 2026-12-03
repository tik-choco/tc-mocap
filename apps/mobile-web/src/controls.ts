import { copy } from './ui/copy';
/** Optional image-capture controls absent from some browser DOM declarations. */
export interface CameraSettings extends MediaTrackSettings {
  focusMode?: string;
  exposureMode?: string;
  whiteBalanceMode?: string;
  zoom?: number;
}

interface CameraCapabilities extends MediaTrackCapabilities {
  focusMode?: string[];
  exposureMode?: string[];
  whiteBalanceMode?: string[];
  zoom?: { min: number; max: number; step?: number };
}

/** Request each supported control independently; failures never stop capture. */
export async function stabilizeCamera(track: MediaStreamTrack): Promise<void> {
  let capabilities: CameraCapabilities;
  let settings: CameraSettings;
  try {
    capabilities = track.getCapabilities() as CameraCapabilities;
    settings = track.getSettings() as CameraSettings;
  } catch { return; }
  const apply = async (entry: object): Promise<void> => {
    try { await track.applyConstraints({ advanced: [entry as MediaTrackConstraintSet] }); }
    catch { /* Unsupported controls remain visible through actual settings. */ }
  };
  for (const mode of ['focusMode', 'exposureMode', 'whiteBalanceMode'] as const) {
    const candidates = mode === 'focusMode' ? ['manual', 'none'] : ['manual'];
    for (const value of candidates) {
      if (!capabilities[mode]?.includes(value)) continue;
      await apply({ [mode]: value });
      try { if ((track.getSettings() as CameraSettings)[mode] === value) break; }
      catch { break; }
    }
  }
  const zoom = settings.zoom;
  if (capabilities.zoom && typeof zoom === 'number' && Number.isFinite(zoom) &&
      zoom >= capabilities.zoom.min && zoom <= capabilities.zoom.max) await apply({ zoom });
}

/** Describe only modes confirmed by getSettings, never requested capabilities. */
export function cameraLocks(settings: CameraSettings) {
  return {
    focusLocked: settings.focusMode === 'manual' || settings.focusMode === 'none',
    exposureLocked: settings.exposureMode === 'manual',
    whiteBalanceLocked: settings.whiteBalanceMode === 'manual',
  };
}

/** Human-readable limitations for controls that could not be confirmed fixed. */
export function controlConstraints(settings: CameraSettings): string[] {
  const locks = cameraLocks(settings);
  return [!locks.focusLocked ? copy.noFocusLock.ja : '',
    !locks.exposureLocked ? copy.noExposureLock.ja : '',
    !locks.whiteBalanceLocked ? copy.noWhiteBalanceLock.ja : ''].filter(Boolean);
}
