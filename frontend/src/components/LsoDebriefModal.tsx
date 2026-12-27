import type { AclsMode, FlightLogSample, RunCompletePacket } from '../types/telemetry';

interface LsoDebriefModalProps {
  data: RunCompletePacket;
  onRetryManual: () => void;
  onRetryAclsNewWave: () => void;
  onCompareSameWave: (nextMode: AclsMode, wavePhaseS: number) => void;
}

const OUTCOME_LABELS: Record<string, string> = {
  TRAPPED: 'WIRE TRAPPED',
  BOLTER: 'BOLTER — NO WIRE',
  RAMP_STRIKE: 'RAMP STRIKE',
  HARD_LANDING: 'HARD LANDING',
  WAVE_OFF: 'WAVE OFF',
  WATER_IMPACT: 'WATER IMPACT',
};

const DECK_HEIGHT_M = 18.0;
const DEG_TO_RAD = Math.PI / 180;

function toPolyline(pts: { x: number; y: number }[]): string {
  return pts.map((p) => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(' ');
}

function getApproachSamples(log: FlightLogSample[]): FlightLogSample[] {
  const out: FlightLogSample[] = [];
  for (const s of log) {
    if (s.status === 'TRAPPED' && s.aoa_deg <= 0.5) break;
    if (s.aoa_deg <= 0.5 && out.length > 5) break;
    out.push(s);
  }
  return out;
}

function GlideslopePlot({ samples, gsDeg }: { samples: FlightLogSample[]; gsDeg: number }) {
  const w = 440;
  const h = 160;
  const pad = { l: 38, r: 12, t: 14, b: 24 };
  const plotW = w - pad.l - pad.r;
  const plotH = h - pad.t - pad.b;

  const maxDist = Math.max(1000, ...samples.map((s) => s.dist_to_td_m));
  const minDist = -25;
  const tanGs = Math.tan(gsDeg * DEG_TO_RAD);

  const idealHeight = (d: number) => Math.max(0, d) * tanGs + 3.13;
  const maxY = Math.max(
    80,
    idealHeight(maxDist) * 1.08,
    ...samples.map((s) => s.alt_msl_m - DECK_HEIGHT_M + 4),
  );
  const minY = -4;

  const mapX = (d: number) => pad.l + ((maxDist - d) / Math.max(1, maxDist - minDist)) * plotW;
  const mapY = (y: number) => pad.t + ((maxY - y) / Math.max(1, maxY - minY)) * plotH;

  const actualPts = samples.map((s) => ({
    x: mapX(s.dist_to_td_m),
    y: mapY(s.alt_msl_m - DECK_HEIGHT_M),
  }));
  const idealPts = [
    { x: mapX(maxDist), y: mapY(idealHeight(maxDist)) },
    { x: mapX(0), y: mapY(idealHeight(0)) },
  ];
  const rampX = mapX(64);
  const zeroY = mapY(0);

  return (
    <div className="debrief-chart-card">
      <div className="chart-header">
        <span>GLIDESLOPE PROFILE</span>
        <span className="chart-legend">── ACTUAL · ╌╌ {gsDeg.toFixed(1)}° BEAM</span>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} className="debrief-svg" aria-label="Glideslope Profile">
        {[0, 20, 40, 60, 80].map((v) =>
          v <= maxY ? (
            <g key={v}>
              <line x1={pad.l} x2={w - pad.r} y1={mapY(v)} y2={mapY(v)} stroke="#222222" strokeWidth="1" />
              <text x={pad.l - 6} y={mapY(v) + 3} fill="#777777" fontSize="9" textAnchor="end">
                {v}
              </text>
            </g>
          ) : null,
        )}
        <line x1={pad.l} x2={w - pad.r} y1={zeroY} y2={zeroY} stroke="#525252" strokeWidth="1" />
        <line x1={rampX} x2={rampX} y1={pad.t} y2={h - pad.b} stroke="#444444" strokeDasharray="3 3" strokeWidth="1" />
        <text x={rampX - 3} y={pad.t + 10} fill="#737373" fontSize="8" textAnchor="end">
          RAMP
        </text>
        <polyline points={toPolyline(idealPts)} fill="none" stroke="#8a8a8a" strokeDasharray="5 4" strokeWidth="1.2" />
        <polyline points={toPolyline(actualPts)} fill="none" stroke="#ffffff" strokeWidth="1.8" />
        <text x={pad.l} y={h - 6} fill="#777777" fontSize="9">
          {Math.round(maxDist)} m
        </text>
        <text x={mapX(0)} y={h - 6} fill="#777777" fontSize="9" textAnchor="middle">
          TD
        </text>
        <text x={pad.l + 4} y={pad.t + 9} fill="#737373" fontSize="8">
          m AGL
        </text>
      </svg>
    </div>
  );
}

function LineupPlot({ samples }: { samples: FlightLogSample[] }) {
  const w = 440;
  const h = 160;
  const pad = { l: 38, r: 12, t: 14, b: 24 };
  const plotW = w - pad.l - pad.r;
  const plotH = h - pad.t - pad.b;

  const maxDist = Math.max(1000, ...samples.map((s) => s.dist_to_td_m));
  const minDist = -25;
  const maxAbsLat = Math.max(16, ...samples.map((s) => Math.abs(s.lat_offset_m) + 2));

  const mapX = (d: number) => pad.l + ((maxDist - d) / Math.max(1, maxDist - minDist)) * plotW;
  const mapY = (lat: number) => pad.t + ((maxAbsLat - lat) / Math.max(1, maxAbsLat * 2)) * plotH;

  const pts = samples.map((s) => ({ x: mapX(s.dist_to_td_m), y: mapY(s.lat_offset_m) }));
  const rampX = mapX(64);

  return (
    <div className="debrief-chart-card">
      <div className="chart-header">
        <span>LATERAL LINEUP</span>
        <span className="chart-legend">── PATH · ╌╌ ±13 m DECK EDGE</span>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} className="debrief-svg" aria-label="Lateral Lineup Plot">
        <line x1={pad.l} x2={w - pad.r} y1={mapY(13)} y2={mapY(13)} stroke="#383838" strokeDasharray="3 4" strokeWidth="1" />
        <line x1={pad.l} x2={w - pad.r} y1={mapY(0)} y2={mapY(0)} stroke="#737373" strokeDasharray="5 4" strokeWidth="1" />
        <line x1={pad.l} x2={w - pad.r} y1={mapY(-13)} y2={mapY(-13)} stroke="#383838" strokeDasharray="3 4" strokeWidth="1" />
        <line x1={rampX} x2={rampX} y1={pad.t} y2={h - pad.b} stroke="#444444" strokeDasharray="3 3" strokeWidth="1" />

        <text x={pad.l - 6} y={mapY(13) + 3} fill="#777777" fontSize="9" textAnchor="end">
          +13
        </text>
        <text x={pad.l - 6} y={mapY(0) + 3} fill="#777777" fontSize="9" textAnchor="end">
          0
        </text>
        <text x={pad.l - 6} y={mapY(-13) + 3} fill="#777777" fontSize="9" textAnchor="end">
          -13
        </text>
        <text x={rampX - 3} y={pad.t + 10} fill="#737373" fontSize="8" textAnchor="end">
          RAMP
        </text>
        <text x={pad.l + 4} y={pad.t + 9} fill="#737373" fontSize="8">
          +R / -L (m)
        </text>

        <polyline points={toPolyline(pts)} fill="none" stroke="#ffffff" strokeWidth="1.8" />
        <text x={pad.l} y={h - 6} fill="#777777" fontSize="9">
          {Math.round(maxDist)} m
        </text>
        <text x={mapX(0)} y={h - 6} fill="#777777" fontSize="9" textAnchor="middle">
          TD
        </text>
      </svg>
    </div>
  );
}

function DeckSyncPlot({
  samples,
  rampCrossT,
  rampVzAtCross,
}: {
  samples: FlightLogSample[];
  rampCrossT: number | null;
  rampVzAtCross: number | null;
}) {
  const w = 900;
  const h = 152;
  const pad = { l: 42, r: 44, t: 16, b: 24 };
  const plotW = w - pad.l - pad.r;
  const plotH = h - pad.t - pad.b;

  const tEnd = samples.length ? samples[samples.length - 1].t : 10;
  const windowSamples = samples.filter((s) => s.t >= tEnd - 8.5);
  const tStart = windowSamples.length ? windowSamples[0].t : Math.max(0, tEnd - 8.5);
  const tSpan = Math.max(0.5, tEnd - tStart);

  const rampAlts = windowSamples.map((s) => s.ramp_alt_m);
  const rampVzs = windowSamples.map((s) => s.ramp_vz_up_ms);
  const altMin = Math.min(14.5, ...rampAlts) - 0.3;
  const altMax = Math.max(21.5, ...rampAlts) + 0.3;
  const vzMax = Math.max(2.2, ...rampVzs.map((v) => Math.abs(v))) + 0.2;

  const mapX = (t: number) => pad.l + ((t - tStart) / tSpan) * plotW;
  const mapAltY = (a: number) => pad.t + ((altMax - a) / Math.max(0.2, altMax - altMin)) * plotH;
  const mapVzY = (v: number) => pad.t + ((vzMax - v) / Math.max(0.2, vzMax * 2)) * plotH;

  const altPts = windowSamples.map((s) => ({ x: mapX(s.t), y: mapAltY(s.ramp_alt_m) }));
  const vzPts = windowSamples.map((s) => ({ x: mapX(s.t), y: mapVzY(s.ramp_vz_up_ms) }));
  const rampInWin = rampCrossT !== null && rampCrossT >= tStart && rampCrossT <= tEnd;

  return (
    <div className="debrief-chart-card">
      <div className="chart-header">
        <span>DECK HEAVE &amp; RAMP VELOCITY SYNC (FINAL 8.5s)</span>
        <span className="chart-legend">
          ── RAMP ALT (m) · ╌╌ RAMP Vz (+UP m/s)
          {rampVzAtCross !== null ? ` · CROSS ${rampVzAtCross >= 0 ? '+' : ''}${rampVzAtCross.toFixed(2)} m/s` : ''}
        </span>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} className="debrief-svg" aria-label="Deck Motion Sync Plot">
        <line x1={pad.l} x2={w - pad.r} y1={mapAltY(18.0)} y2={mapAltY(18.0)} stroke="#2e2e2e" strokeWidth="1" />
        <line x1={pad.l} x2={w - pad.r} y1={mapVzY(0)} y2={mapVzY(0)} stroke="#404040" strokeDasharray="2 4" strokeWidth="1" />

        <text x={pad.l - 6} y={pad.t + 4} fill="#8a8a8a" fontSize="9" textAnchor="end">
          {altMax.toFixed(1)}
        </text>
        <text x={pad.l - 6} y={mapAltY(18.0) + 3} fill="#777777" fontSize="9" textAnchor="end">
          18.0
        </text>
        <text x={pad.l - 6} y={h - pad.b + 2} fill="#8a8a8a" fontSize="9" textAnchor="end">
          {altMin.toFixed(1)}
        </text>

        <text x={w - pad.r + 6} y={pad.t + 4} fill="#8a8a8a" fontSize="9" textAnchor="start">
          +{vzMax.toFixed(1)}
        </text>
        <text x={w - pad.r + 6} y={mapVzY(0) + 3} fill="#777777" fontSize="9" textAnchor="start">
          0.0
        </text>
        <text x={w - pad.r + 6} y={h - pad.b + 2} fill="#8a8a8a" fontSize="9" textAnchor="start">
          -{vzMax.toFixed(1)}
        </text>

        {rampInWin && rampCrossT !== null && (
          <g>
            <line
              x1={mapX(rampCrossT)}
              x2={mapX(rampCrossT)}
              y1={pad.t}
              y2={h - pad.b}
              stroke="#ffffff"
              strokeDasharray="3 3"
              strokeWidth="1.2"
            />
            <text x={mapX(rampCrossT) - 5} y={pad.t + 10} fill="#ffffff" fontSize="8" textAnchor="end">
              RAMP CROSS ({rampCrossT.toFixed(1)}s)
            </text>
          </g>
        )}

        <polyline points={toPolyline(vzPts)} fill="none" stroke="#9a9a9a" strokeDasharray="5 3" strokeWidth="1.3" />
        <polyline points={toPolyline(altPts)} fill="none" stroke="#ffffff" strokeWidth="1.9" />

        <text x={pad.l} y={h - 6} fill="#777777" fontSize="9">
          {tStart.toFixed(1)} s
        </text>
        <text x={w - pad.r} y={h - 6} fill="#777777" fontSize="9" textAnchor="end">
          {tEnd.toFixed(1)} s
        </text>
      </svg>
    </div>
  );
}

export function LsoDebriefModal({
  data,
  onRetryManual,
  onRetryAclsNewWave,
  onCompareSameWave,
}: LsoDebriefModalProps) {
  const { recovery, lso } = data;
  const samples = getApproachSamples(data.flight_log);

  const exportJson = () => {
    const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    const modeTag = data.acls_enabled ? `acls-${data.acls_mode.toLowerCase()}` : 'manual';
    a.download = `vrodh-ss${data.sea_state}-${modeTag}-${recovery.status.toLowerCase()}.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const gradeText = lso?.grade_code ?? recovery.status;
  const isUnderlinedOk = gradeText === '_OK_';
  const altMode: AclsMode = data.acls_mode === 'COMP' ? 'BASE' : 'COMP';
  const modeLabel = data.acls_enabled ? `ACLS ${data.acls_mode}` : 'MANUAL FBW';

  return (
    <div className="overlay-backdrop">
      <div className="debrief-modal">
        <div className="debrief-header">
          <div className="debrief-title-block">
            <div className="debrief-eyebrow">
              LSO DEBRIEF // {data.sea_state_label.toUpperCase()} · {data.wod_kts.toFixed(0)} KT WOD ·{' '}
              {modeLabel} · PHASE {data.wave_phase_s.toFixed(1)}s
            </div>
            <div className="debrief-headline">
              {OUTCOME_LABELS[recovery.status] ?? recovery.status}
              {recovery.wire_caught ? ` #${recovery.wire_caught}` : ''}
            </div>
            {lso && <div className="debrief-shorthand">{lso.shorthand}</div>}
          </div>

          <div className="grade-badge">
            <span className={`grade-code ${isUnderlinedOk ? 'grade-underlined' : ''}`}>
              {isUnderlinedOk ? 'OK' : gradeText}
            </span>
            <span className="grade-pts">
              {lso?.points !== null && lso?.points !== undefined ? `${lso.points.toFixed(2)} / 4.00` : 'UNGRADED'}
            </span>
            <span className="grade-label">{lso?.grade_label ?? ''}</span>
          </div>
        </div>

        <div className="debrief-kpis">
          <div className="kpi-cell">
            <span className="stat-label">RAMP CLEARANCE</span>
            <span className="stat-value">
              {recovery.ramp_clearance_m !== null ? `${recovery.ramp_clearance_m.toFixed(2)} m` : '--'}
            </span>
          </div>
          <div className="kpi-cell">
            <span className="stat-label">REL SINK AT TD</span>
            <span className="stat-value">
              {recovery.touchdown_sink_rel_ms !== null ? `${recovery.touchdown_sink_rel_ms.toFixed(2)} m/s` : '--'}
            </span>
          </div>
          <div className="kpi-cell">
            <span className="stat-label">TD IAS / AOA</span>
            <span className="stat-value">
              {recovery.touchdown_ias_kts !== null
                ? `${recovery.touchdown_ias_kts.toFixed(1)} kt / ${recovery.touchdown_aoa_deg?.toFixed(1) ?? '--'}°`
                : '--'}
            </span>
          </div>
          <div className="kpi-cell">
            <span className="stat-label">GS RMS ERROR</span>
            <span className="stat-value">{lso ? `${lso.gs_rms_deg.toFixed(2)}°` : '--'}</span>
          </div>
          <div className="kpi-cell">
            <span className="stat-label">TD LINEUP / RUNOUT</span>
            <span className="stat-value">
              {recovery.touchdown_lat_m !== null ? `${recovery.touchdown_lat_m >= 0 ? '+' : ''}${recovery.touchdown_lat_m.toFixed(2)} m` : '--'}
              {recovery.runout_distance_m > 0 ? ` / ${recovery.runout_distance_m.toFixed(0)} m` : ''}
            </span>
          </div>
        </div>

        {lso && (
          <div className="phase-strip">
            {lso.phases.map((p) => (
              <div key={p.code} className="phase-cell">
                <div className="phase-top">
                  <strong>{p.code}</strong>
                  <span>{p.label}</span>
                </div>
                <div className="phase-calls">{p.calls.join(' ')}</div>
                <div className="phase-meta">
                  {p.gs_mean_m !== null ? `GS ${p.gs_mean_m >= 0 ? '+' : ''}${p.gs_mean_m.toFixed(1)}m` : '--'}
                  {' · '}
                  {p.aoa_mean_deg !== null ? `AOA ${p.aoa_mean_deg.toFixed(1)}°` : '--'}
                </div>
              </div>
            ))}
          </div>
        )}

        <div className="charts-grid-2">
          <GlideslopePlot samples={samples} gsDeg={lso?.glideslope_deg ?? 3.5} />
          <LineupPlot samples={samples} />
        </div>

        <DeckSyncPlot
          samples={samples}
          rampCrossT={lso?.ramp_crossing_t ?? null}
          rampVzAtCross={lso?.ramp_vz_at_cross_ms ?? null}
        />

        {lso && lso.notes.length > 0 && (
          <div className="debrief-notes">
            {lso.notes.map((line, i) => (
              <div key={i} className="debrief-note-line">
                &gt; {line}
              </div>
            ))}
          </div>
        )}

        <div className="modal-actions">
          <button className="hud-btn" onClick={exportJson}>
            EXPORT JSON ({data.sample_count})
          </button>
          <button
            className="hud-btn"
            onClick={() => onCompareSameWave(altMode, data.wave_phase_s)}
          >
            RE-FLY {altMode} (SAME WAVE)
          </button>
          <button className="hud-btn" onClick={onRetryAclsNewWave}>
            NEW WAVE (ACLS)
          </button>
          <button className="hud-btn active" onClick={onRetryManual}>
            FLY MANUAL [R]
          </button>
        </div>
      </div>
    </div>
  );
}