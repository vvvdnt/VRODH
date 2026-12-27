export type AclsMode = 'BASE' | 'COMP';

export interface AclsDiagnostics {
  z_comp_m: number;
  t_go_td_s: number;
  pred_td_offset_m: number;
  pred_td_vz_ms: number;
  pred_ramp_offset_m: number;
}

export interface AircraftTelemetry {
  t: number;
  pos_ned: [number, number, number];
  vel_ned: [number, number, number];
  eye_ned: [number, number, number];
  gear_ned: [number, number, number];
  hook_ned: [number, number, number];
  alt_msl_m: number;
  ias_kts: number;
  groundspeed_kts: number;
  aoa_deg: number;
  pitch_deg: number;
  roll_deg: number;
  heading_deg: number;
  gamma_deg: number;
  track_deg: number;
  sink_rate_ms: number;
  throttle_pct: number;
  target_pitch_deg: number;
  target_roll_deg: number;
  s_fwd_m: number;
  dist_to_td_m: number;
  lat_offset_m: number;
  gear_s_m: number;
  gear_height_m: number;
  hook_s_m: number;
  hook_lat_m: number;
  hook_height_m: number;
  gs_dev_m: number;
  gs_error_deg: number;
  meatball_norm: number;
}

export interface DeckSnapshot {
  t: number;
  sea_state: number;
  sea_state_label: string;
  wave_phase_s?: number;
  wod_kts: number;
  ship_speed_kts: number;
  heave_m: number;
  pitch_deg: number;
  roll_deg: number;
  ramp_center_ned: [number, number, number];
  ramp_alt_m: number;
  ramp_vz_up_ms: number;
  td_point_ned: [number, number, number];
  td_vz_up_ms: number;
  deck_corners_ned: [number, number, number][];
  centerline_ned: [[number, number, number], [number, number, number]];
  wires_ned: [[number, number, number], [number, number, number]][];
  iflols_ned: [number, number, number];
}

export interface RecoveryStatus {
  status:
    | 'APPROACH'
    | 'TRAPPED'
    | 'BOLTER'
    | 'RAMP_STRIKE'
    | 'HARD_LANDING'
    | 'WAVE_OFF'
    | 'WATER_IMPACT';
  wire_caught: number | null;
  ramp_clearance_m: number | null;
  touchdown_s_m: number | null;
  touchdown_lat_m: number | null;
  touchdown_sink_rel_ms: number | null;
  touchdown_ias_kts: number | null;
  touchdown_aoa_deg: number | null;
  deck_vz_at_td_ms: number | null;
  runout_distance_m: number;
  is_terminal: boolean;
}

export interface TelemetryPacket {
  type: 'telemetry';
  sim_time: number;
  paused: boolean;
  acls_enabled: boolean;
  acls_mode: AclsMode;
  acls_diag: AclsDiagnostics | null;
  sea_state: number;
  wave_phase_s: number;
  controls: {
    pitch: number;
    roll: number;
    throttle: number;
    mil: boolean;
  };
  aircraft: AircraftTelemetry;
  deck: DeckSnapshot;
  recovery: RecoveryStatus;
  log_count: number;
}

export interface FlightLogSample {
  t: number;
  status?: string;
  dist_to_td_m: number;
  s_fwd_m: number;
  alt_msl_m: number;
  hook_height_m: number;
  lat_offset_m: number;
  ias_kts: number;
  aoa_deg: number;
  pitch_deg: number;
  sink_rate_ms: number;
  gs_dev_m: number;
  gs_error_deg: number;
  meatball_norm: number;
  throttle_pct: number;
  z_comp_m?: number;
  ramp_alt_m: number;
  ramp_vz_up_ms: number;
  deck_pitch_deg: number;
  deck_roll_deg: number;
}

export interface LsoPhaseSummary {
  code: string;
  label: string;
  calls: string[];
  sample_count: number;
  gs_mean_m: number | null;
  aoa_mean_deg: number | null;
  lat_mean_m: number | null;
}

export interface LsoReport {
  grade_code: string;
  grade_label: string;
  points: number | null;
  shorthand: string;
  glideslope_deg: number;
  gs_rms_deg: number;
  aoa_rms_deg: number;
  lat_rms_m: number;
  max_sink_ic_ar_ms: number;
  ramp_crossing_t: number | null;
  ramp_vz_at_cross_ms: number | null;
  phases: LsoPhaseSummary[];
  notes: string[];
}

export interface RunCompletePacket {
  type: 'run_complete';
  sea_state: number;
  sea_state_label: string;
  wave_phase_s: number;
  wod_kts: number;
  acls_enabled: boolean;
  acls_mode: AclsMode;
  recovery: RecoveryStatus;
  lso?: LsoReport;
  sample_count: number;
  flight_log: FlightLogSample[];
}