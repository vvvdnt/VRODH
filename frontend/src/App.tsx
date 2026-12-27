import { useEffect, useRef, useState } from 'react';
import { CarrierHudCanvas } from './components/CarrierHudCanvas';
import { LsoDebriefModal } from './components/LsoDebriefModal';
import type { AclsMode, RunCompletePacket, TelemetryPacket } from './types/telemetry';

const WS_URL = 'ws://127.0.0.1:8000/ws/sim';

export function App() {
  const wsRef = useRef<WebSocket | null>(null);
  const telemetryRef = useRef<TelemetryPacket | null>(null);
  const pressedKeysRef = useRef<Set<string>>(new Set());

  const [connected, setConnected] = useState(false);
  const [hudData, setHudData] = useState<TelemetryPacket | null>(null);
  const [runComplete, setRunComplete] = useState<RunCompletePacket | null>(null);

  const sendJson = (payload: Record<string, unknown>) => {
    const ws = wsRef.current;
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(payload));
    }
  };

  const resetRun = (
    enableAcls: boolean,
    mode?: AclsMode,
    wavePhaseS?: number,
  ) => {
    setRunComplete(null);
    if (mode) {
      sendJson({ type: 'set_acls_mode', mode });
    }
    sendJson({ type: 'set_acls', enabled: enableAcls });
    sendJson({
      type: 'reset',
      paused: false,
      ...(wavePhaseS !== undefined ? { wave_phase_s: wavePhaseS } : { randomize_wave: true }),
    });
  };

  // WebSocket lifecycle
  useEffect(() => {
    let closedByCleanup = false;
    let reconnectTimer = 0;

    const connect = () => {
      const ws = new WebSocket(WS_URL);
      wsRef.current = ws;

      ws.onopen = () => {
        setConnected(true);
      };

      ws.onmessage = (evt) => {
        const msg = JSON.parse(evt.data) as TelemetryPacket | RunCompletePacket;
        if (msg.type === 'telemetry') {
          telemetryRef.current = msg;
          setHudData(msg);
          if (!msg.recovery.is_terminal) {
            setRunComplete(null);
          }
        } else if (msg.type === 'run_complete') {
          setRunComplete(msg);
        }
      };

      ws.onclose = () => {
        setConnected(false);
        if (!closedByCleanup) {
          reconnectTimer = window.setTimeout(connect, 1200);
        }
      };

      ws.onerror = () => {
        ws.close();
      };
    };

    connect();

    return () => {
      closedByCleanup = true;
      window.clearTimeout(reconnectTimer);
      wsRef.current?.close();
    };
  }, []);

  // Keyboard flight controls & instant commands
  useEffect(() => {
    const sendControlState = () => {
      const keys = pressedKeysRef.current;
      let pitch = 0;
      if (keys.has('KeyS') || keys.has('ArrowDown')) pitch += 1;
      if (keys.has('KeyW') || keys.has('ArrowUp')) pitch -= 1;

      let roll = 0;
      if (keys.has('KeyD') || keys.has('ArrowRight')) roll += 1;
      if (keys.has('KeyA') || keys.has('ArrowLeft')) roll -= 1;

      let throttle = 0;
      if (keys.has('ShiftLeft') || keys.has('ShiftRight') || keys.has('KeyE')) throttle += 1;
      if (keys.has('KeyQ') || keys.has('ControlLeft') || keys.has('ControlRight')) throttle -= 1;

      const mil = keys.has('KeyF');
      sendJson({ type: 'controls', pitch, roll, throttle, mil });
    };

    const handleKeyDown = (e: KeyboardEvent) => {
      if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].includes(e.code)) {
        e.preventDefault();
      }

      if (!e.repeat) {
        if (e.code === 'Space') {
          sendJson({ type: 'toggle_acls' });
          return;
        }
        if (e.code === 'KeyC') {
          sendJson({ type: 'toggle_acls_mode' });
          return;
        }
        if (e.code === 'KeyP') {
          sendJson({ type: 'toggle_pause' });
          return;
        }
        if (e.code === 'KeyR') {
          setRunComplete(null);
          sendJson({ type: 'reset', paused: false, randomize_wave: true });
          return;
        }
        if (e.code === 'Digit1') {
          sendJson({ type: 'set_sea_state', level: 3 });
          return;
        }
        if (e.code === 'Digit2') {
          sendJson({ type: 'set_sea_state', level: 4 });
          return;
        }
        if (e.code === 'Digit3') {
          sendJson({ type: 'set_sea_state', level: 5 });
          return;
        }
      }

      pressedKeysRef.current.add(e.code);
      sendControlState();
    };

    const handleKeyUp = (e: KeyboardEvent) => {
      pressedKeysRef.current.delete(e.code);
      sendControlState();
    };

    const handleBlur = () => {
      pressedKeysRef.current.clear();
      sendControlState();
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    window.addEventListener('blur', handleBlur);
    const controlPump = window.setInterval(sendControlState, 50);

    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
      window.removeEventListener('blur', handleBlur);
      window.clearInterval(controlPump);
    };
  }, []);

  const deck = hudData?.deck;
  const aclsMode = hudData?.acls_mode ?? 'COMP';

  return (
    <div className="app-shell">
      <CarrierHudCanvas telemetryRef={telemetryRef} />

      <header className="topbar">
        <div className="brand-group">
          <span className="brand-title">VRODH</span>
          <span className="brand-tag">STOBAR CARRIER RECOVERY // 6-DOF</span>
        </div>

        <div className="top-metrics">
          <span className="metric-chip">
            <i className={connected ? 'dot-online' : 'dot-offline'} />
            <strong>{connected ? 'LINK 60HZ' : 'OFFLINE'}</strong>
          </span>
          <span className="metric-chip">
            SEA <strong>SS-{deck?.sea_state ?? 4}</strong>
          </span>
          <span className="metric-chip">
            WOD <strong>{deck ? deck.wod_kts.toFixed(0) : '--'} KT</strong>
          </span>
          <span className="metric-chip">
            DECK P/R{' '}
            <strong>
              {deck ? `${deck.pitch_deg.toFixed(1)}° / ${deck.roll_deg.toFixed(1)}°` : '--'}
            </strong>
          </span>
          <span className="metric-chip">
            MODE{' '}
            <strong>
              {hudData?.acls_enabled ? `ACLS ${aclsMode}` : 'MANUAL FBW'}
            </strong>
          </span>
        </div>
      </header>

      {hudData?.paused && !runComplete && (
        <div className="overlay-backdrop">
          <div className="modal-card">
            <div className="modal-title">VRODH</div>
            <p className="modal-sub">
              3/4-mile final approach, INS Vikrant-class angled deck (3.5° optical beam, 28 kt
              WOD, Sea State {hudData.sea_state}). Toggle <strong>DMC [C]</strong> to compare
              static glideslope (<strong>BASE</strong>) vs. predictive deck-motion compensation
              (<strong>COMP</strong>).
            </p>
            <div className="modal-actions">
              <button
                className="hud-btn"
                onClick={() => {
                  sendJson({ type: 'set_acls_mode', mode: 'BASE' });
                  sendJson({ type: 'set_acls', enabled: true });
                  sendJson({ type: 'set_paused', paused: false });
                }}
              >
                ACLS BASE
              </button>
              <button
                className="hud-btn"
                onClick={() => {
                  sendJson({ type: 'set_acls_mode', mode: 'COMP' });
                  sendJson({ type: 'set_acls', enabled: true });
                  sendJson({ type: 'set_paused', paused: false });
                }}
              >
                ACLS COMP
              </button>
              <button
                className="hud-btn active"
                onClick={() => {
                  sendJson({ type: 'set_acls', enabled: false });
                  sendJson({ type: 'set_paused', paused: false });
                }}
              >
                FLY MANUAL [P]
              </button>
            </div>
          </div>
        </div>
      )}

      {runComplete && (
        <LsoDebriefModal
          data={runComplete}
          onRetryManual={() => resetRun(false)}
          onRetryAclsNewWave={() => resetRun(true, runComplete.acls_mode)}
          onCompareSameWave={(nextMode, wavePhaseS) =>
            resetRun(true, nextMode, wavePhaseS)
          }
        />
      )}

      <footer className="bottombar">
        <div className="keyhints">
          <span>
            <kbd>W/S</kbd> PITCH
          </span>
          <span>
            <kbd>A/D</kbd> ROLL
          </span>
          <span>
            <kbd>E/Q</kbd> THR
          </span>
          <span>
            <kbd>F</kbd> MIL
          </span>
          <span>
            <kbd>SPACE</kbd> ACLS
          </span>
          <span>
            <kbd>C</kbd> DMC
          </span>
          <span>
            <kbd>R</kbd> RESET
          </span>
        </div>

        <div className="controls-row">
          {[3, 4, 5].map((lvl) => (
            <button
              key={lvl}
              className={`hud-btn ${hudData?.sea_state === lvl ? 'active' : ''}`}
              onClick={() => sendJson({ type: 'set_sea_state', level: lvl })}
            >
              SS{lvl}
            </button>
          ))}
          <button
            className={`hud-btn ${hudData?.acls_enabled ? 'active' : ''}`}
            onClick={() => sendJson({ type: 'toggle_acls' })}
          >
            ACLS
          </button>
          <button
            className={`hud-btn ${aclsMode === 'COMP' ? 'active' : ''}`}
            onClick={() => sendJson({ type: 'toggle_acls_mode' })}
          >
            DMC:{aclsMode}
          </button>
          <button
            className="hud-btn"
            onClick={() => sendJson({ type: 'toggle_pause' })}
          >
            {hudData?.paused ? 'RESUME' : 'PAUSE'}
          </button>
          <button
            className="hud-btn"
            onClick={() => {
              setRunComplete(null);
              sendJson({ type: 'reset', paused: false, randomize_wave: true });
            }}
          >
            RESET
          </button>
        </div>
      </footer>
    </div>
  );
}

export default App;