import { useEffect, useRef } from 'react';
import type { RefObject } from 'react';
import type { TelemetryPacket } from '../types/telemetry';
import {
  clipAndProjectPolygon,
  clipAndProjectSegment,
  mat3MulVec,
  projectBodyPoint,
  projectPoint,
  rotationNedToBody,
} from '../utils/projection';
import type { Vec3 } from '../utils/projection';

interface CarrierHudCanvasProps {
  telemetryRef: RefObject<TelemetryPacket | null>;
}

const DEG_TO_RAD = Math.PI / 180;
const ON_SPEED_AOA_DEG = 9.1;

function drawPolygon(
  ctx: CanvasRenderingContext2D,
  pts: { x: number; y: number }[],
  fill?: string,
  stroke?: string,
  lineWidth = 1,
) {
  if (pts.length < 3) return;
  ctx.beginPath();
  ctx.moveTo(pts[0].x, pts[0].y);
  for (let i = 1; i < pts.length; i++) {
    ctx.lineTo(pts[i].x, pts[i].y);
  }
  ctx.closePath();
  if (fill) {
    ctx.fillStyle = fill;
    ctx.fill();
  }
  if (stroke) {
    ctx.strokeStyle = stroke;
    ctx.lineWidth = lineWidth;
    ctx.stroke();
  }
}

export function CarrierHudCanvas({ telemetryRef }: CarrierHudCanvasProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    let rafId = 0;

    const resize = () => {
      const dpr = window.devicePixelRatio || 1;
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      canvas.width = Math.max(1, Math.floor(w * dpr));
      canvas.height = Math.max(1, Math.floor(h * dpr));
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    };

    resize();
    window.addEventListener('resize', resize);

    const render = (nowMs: number) => {
      const w = canvas.clientWidth;
      const h = canvas.clientHeight;
      const cx = w * 0.5;
      const cy = h * 0.46;
      const focalPx = h * 1.15;

      // Clear sky to pure dark tactical black
      ctx.fillStyle = '#000000';
      ctx.fillRect(0, 0, w, h);

      const pkt = telemetryRef.current;
      if (!pkt) {
        ctx.fillStyle = '#a3a3a3';
        ctx.font = '13px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        ctx.fillText('AWAITING TELEMETRY STREAM // ws://127.0.0.1:8000/ws/sim', cx, cy);
        rafId = window.requestAnimationFrame(render);
        return;
      }

      const { aircraft: ac, deck, recovery } = pkt;
      const eye: Vec3 = ac.eye_ned;
      const rN2B = rotationNedToBody(ac.roll_deg, ac.pitch_deg, ac.heading_deg);

      const hdgRad = ac.heading_deg * DEG_TO_RAD;
      const fwdHoriz: Vec3 = [Math.cos(hdgRad), Math.sin(hdgRad), 0];
      const rightHoriz: Vec3 = [-Math.sin(hdgRad), Math.cos(hdgRad), 0];

      // 1. Dynamic Ocean Horizon Polygon (below pitch/roll-aligned horizon)
      const seaFar = 12000;
      const hzLeft = projectBodyPoint(
        mat3MulVec(rN2B, [
          fwdHoriz[0] * seaFar - rightHoriz[0] * seaFar * 1.5,
          fwdHoriz[1] * seaFar - rightHoriz[1] * seaFar * 1.5,
          0,
        ]),
        cx,
        cy,
        focalPx,
      );
      const hzRight = projectBodyPoint(
        mat3MulVec(rN2B, [
          fwdHoriz[0] * seaFar + rightHoriz[0] * seaFar * 1.5,
          fwdHoriz[1] * seaFar + rightHoriz[1] * seaFar * 1.5,
          0,
        ]),
        cx,
        cy,
        focalPx,
      );

      if (hzLeft && hzRight) {
        const dx = hzRight.x - hzLeft.x;
        const dy = hzRight.y - hzLeft.y;
        const len = Math.hypot(dx, dy) || 1;
        const ux = dx / len;
        const uy = dy / len;
        const nx = -uy; // normal pointing toward "down" into ocean
        const ny = ux;
        const span = Math.max(w, h) * 3;
        drawPolygon(
          ctx,
          [
            { x: cx - ux * span, y: (hzLeft.y + hzRight.y) * 0.5 - uy * span },
            { x: cx + ux * span, y: (hzLeft.y + hzRight.y) * 0.5 + uy * span },
            { x: cx + ux * span + nx * span, y: (hzLeft.y + hzRight.y) * 0.5 + uy * span + ny * span },
            { x: cx - ux * span + nx * span, y: (hzLeft.y + hzRight.y) * 0.5 - uy * span + ny * span },
          ],
          '#090909',
        );
      }

      // 2. Subtle Sea Grid (motion & speed cues along heading)
      ctx.strokeStyle = '#1b1b1b';
      ctx.lineWidth = 1;
      const baseNorth = Math.floor(eye[0] / 250) * 250;
      for (let i = 0; i <= 8; i++) {
        const xLine = baseNorth + i * 250;
        const seg = clipAndProjectSegment(
          [xLine, eye[1] - 900, 0],
          [xLine, eye[1] + 900, 0],
          eye,
          rN2B,
          cx,
          cy,
          focalPx,
        );
        if (seg) {
          ctx.beginPath();
          ctx.moveTo(seg[0].x, seg[0].y);
          ctx.lineTo(seg[1].x, seg[1].y);
          ctx.stroke();
        }
      }

      // 3. Carrier Hull Drop-Walls, Wake Lines & 3D Angled Flight Deck
      const corners = deck.deck_corners_ned;
      if (corners.length === 4) {
        const waterline = corners.map((c): Vec3 => [c[0], c[1], 0]);

        // Twin stern wake lines at sea level (gives sharp approach lineup reference)
        const wakeLen = 420;
        const sternLeft = waterline[0];
        const sternRight = waterline[1];
        ctx.strokeStyle = 'rgba(255,255,255,0.20)';
        ctx.lineWidth = 1.25;
        ctx.setLineDash([8, 10]);
        for (const [pt, spread] of [
          [sternLeft, -18],
          [sternRight, 18],
        ] as const) {
          const wSeg = clipAndProjectSegment(
            pt,
            [pt[0] - wakeLen, pt[1] + spread, 0],
            eye,
            rN2B,
            cx,
            cy,
            focalPx,
          );
          if (wSeg) {
            ctx.beginPath();
            ctx.moveTo(wSeg[0].x, wSeg[0].y);
            ctx.lineTo(wSeg[1].x, wSeg[1].y);
            ctx.stroke();
          }
        }
        ctx.setLineDash([]);

        // Aft stern vertical wall (the critical wall below the ramp)
        const sternWall = clipAndProjectPolygon(
          [corners[0], corners[1], waterline[1], waterline[0]],
          eye,
          rN2B,
          cx,
          cy,
          focalPx,
        );
        drawPolygon(ctx, sternWall, '#111111', '#525252', 1.2);

        // Port and starboard hull sides
        const portWall = clipAndProjectPolygon(
          [corners[3], corners[0], waterline[0], waterline[3]],
          eye,
          rN2B,
          cx,
          cy,
          focalPx,
        );
        drawPolygon(ctx, portWall, '#0c0c0c', '#3d3d3d', 1);

        const stbdWall = clipAndProjectPolygon(
          [corners[1], corners[2], waterline[2], waterline[1]],
          eye,
          rN2B,
          cx,
          cy,
          focalPx,
        );
        drawPolygon(ctx, stbdWall, '#101010', '#3d3d3d', 1);

        // Main angled landing deck surface
        const deckPoly = clipAndProjectPolygon(corners, eye, rN2B, cx, cy, focalPx);
        drawPolygon(ctx, deckPoly, '#1a1a1a', '#e5e5e5', 1.6);

        // Emphasized stern ramp lip bar (white, bold)
        const rampSeg = clipAndProjectSegment(corners[0], corners[1], eye, rN2B, cx, cy, focalPx);
        if (rampSeg) {
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 3;
          ctx.beginPath();
          ctx.moveTo(rampSeg[0].x, rampSeg[0].y);
          ctx.lineTo(rampSeg[1].x, rampSeg[1].y);
          ctx.stroke();
        }
      }

      // Angled centerline dashed stripe
      const clSeg = clipAndProjectSegment(
        deck.centerline_ned[0],
        deck.centerline_ned[1],
        eye,
        rN2B,
        cx,
        cy,
        focalPx,
      );
      if (clSeg) {
        ctx.strokeStyle = 'rgba(255,255,255,0.85)';
        ctx.lineWidth = 1.6;
        ctx.setLineDash([12, 8]);
        ctx.beginPath();
        ctx.moveTo(clSeg[0].x, clSeg[0].y);
        ctx.lineTo(clSeg[1].x, clSeg[1].y);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // 4 Arresting Wires
      deck.wires_ned.forEach((wire, idx) => {
        const wSeg = clipAndProjectSegment(wire[0], wire[1], eye, rN2B, cx, cy, focalPx);
        if (!wSeg) return;
        const isTargetWire = idx === 1 || idx === 2; // Wires #2 & #3
        ctx.strokeStyle = isTargetWire ? '#ffffff' : '#a3a3a3';
        ctx.lineWidth = isTargetWire ? 2.4 : 1.5;
        ctx.beginPath();
        ctx.moveTo(wSeg[0].x, wSeg[0].y);
        ctx.lineTo(wSeg[1].x, wSeg[1].y);
        ctx.stroke();

        if (ac.dist_to_td_m < 460) {
          ctx.fillStyle = '#e5e5e5';
          ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
          ctx.textAlign = 'right';
          ctx.fillText(`W${idx + 1}`, wSeg[0].x - 6, wSeg[0].y + 3);
        }
      });

      // Touchdown aimpoint diamond
      const tdPt = projectPoint(deck.td_point_ned, eye, rN2B, cx, cy, focalPx);
      if (tdPt) {
        ctx.strokeStyle = 'rgba(255,255,255,0.75)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(tdPt.x, tdPt.y - 6);
        ctx.lineTo(tdPt.x + 6, tdPt.y);
        ctx.lineTo(tdPt.x, tdPt.y + 6);
        ctx.lineTo(tdPt.x - 6, tdPt.y);
        ctx.closePath();
        ctx.stroke();
      }

      // 4. Horizon-Stabilized Monochrome Pitch Ladder
      ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
      for (let pDeg = -15; pDeg <= 20; pDeg += 5) {
        const pRad = pDeg * DEG_TO_RAD;
        const isHorizon = pDeg === 0;
        const innerDeg = isHorizon ? 0.0 : 2.0;
        const outerDeg = isHorizon ? 26.0 : 7.0;
        const inner = Math.tan(innerDeg * DEG_TO_RAD);
        const outer = Math.tan(outerDeg * DEG_TO_RAD);
        const cp = Math.cos(pRad);
        const sp = Math.sin(pRad);

        const dir: Vec3 = [fwdHoriz[0] * cp, fwdHoriz[1] * cp, -sp];

        ctx.strokeStyle = isHorizon ? 'rgba(255,255,255,0.65)' : 'rgba(255,255,255,0.38)';
        ctx.lineWidth = isHorizon ? 1.4 : 1.0;
        if (pDeg < 0) ctx.setLineDash([5, 4]);

        for (const side of [-1, 1] as const) {
          const b1 = mat3MulVec(rN2B, [
            dir[0] + rightHoriz[0] * inner * side,
            dir[1] + rightHoriz[1] * inner * side,
            dir[2],
          ]);
          const b2 = mat3MulVec(rN2B, [
            dir[0] + rightHoriz[0] * outer * side,
            dir[1] + rightHoriz[1] * outer * side,
            dir[2],
          ]);
          const s1 = projectBodyPoint(b1, cx, cy, focalPx);
          const s2 = projectBodyPoint(b2, cx, cy, focalPx);
          if (!s1 || !s2) continue;

          ctx.beginPath();
          ctx.moveTo(s1.x, s1.y);
          ctx.lineTo(s2.x, s2.y);
          ctx.stroke();

          if (!isHorizon && side === 1) {
            ctx.fillStyle = 'rgba(255,255,255,0.62)';
            ctx.textAlign = 'left';
            ctx.fillText(`${pDeg > 0 ? '+' : ''}${pDeg}`, s2.x + 6, s2.y + 4);
          }
          if (!isHorizon && side === -1) {
            ctx.fillStyle = 'rgba(255,255,255,0.62)';
            ctx.textAlign = 'right';
            ctx.fillText(`${pDeg > 0 ? '+' : ''}${pDeg}`, s2.x - 6, s2.y + 4);
          }
        }
        ctx.setLineDash([]);
      }

      // 5. Aircraft Waterline / Bore-Sight Marker at Center
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(cx - 18, cy);
      ctx.lineTo(cx - 7, cy);
      ctx.lineTo(cx - 4, cy + 5);
      ctx.lineTo(cx, cy);
      ctx.lineTo(cx + 4, cy + 5);
      ctx.lineTo(cx + 7, cy);
      ctx.lineTo(cx + 18, cy);
      ctx.stroke();

      // 6. Velocity Vector (Flight Path Marker) + Real-World AoA E-Bracket
      const velBody = mat3MulVec(rN2B, ac.vel_ned);
      const fpm = projectBodyPoint(velBody, cx, cy, focalPx);
      if (fpm && recovery.status === 'APPROACH') {
        const clampedX = Math.max(80, Math.min(w - 80, fpm.x));
        const clampedY = Math.max(80, Math.min(h - 90, fpm.y));

        // Velocity Vector
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(clampedX, clampedY, 7, 0, Math.PI * 2);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(clampedX - 18, clampedY);
        ctx.lineTo(clampedX - 7, clampedY);
        ctx.moveTo(clampedX + 7, clampedY);
        ctx.lineTo(clampedX + 18, clampedY);
        ctx.moveTo(clampedX, clampedY - 7);
        ctx.lineTo(clampedX, clampedY - 15);
        ctx.stroke();

        // AoA E-Bracket: centered on FPM when AoA == 9.1 deg
        // Slow (AoA > 9.1) pushes bracket UP above FPM; Fast pushes bracket DOWN
        const aoaOffsetPx = (ac.aoa_deg - ON_SPEED_AOA_DEG) * DEG_TO_RAD * focalPx;
        const eY = Math.max(90, Math.min(h - 100, clampedY - aoaOffsetPx));
        const eX = clampedX - 30;
        const isOnSpeed = Math.abs(ac.aoa_deg - ON_SPEED_AOA_DEG) <= 0.7;

        ctx.strokeStyle = isOnSpeed ? '#ffffff' : 'rgba(255,255,255,0.6)';
        ctx.lineWidth = isOnSpeed ? 2.1 : 1.4;
        ctx.beginPath();
        ctx.moveTo(eX + 8, eY - 13);
        ctx.lineTo(eX, eY - 13);
        ctx.lineTo(eX, eY + 13);
        ctx.lineTo(eX + 8, eY + 13);
        ctx.moveTo(eX, eY);
        ctx.lineTo(eX + 6, eY);
        ctx.stroke();
      }

      // 7. Compact Guidance Crosshair (Lineup & Glideslope Needles near center)
      if (recovery.status === 'APPROACH') {
        const gsOffsetPx = Math.max(-55, Math.min(55, ac.gs_dev_m * 6));
        const latOffsetPx = Math.max(-55, Math.min(55, -ac.lat_offset_m * 2.2));
        ctx.strokeStyle = 'rgba(255,255,255,0.22)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(cx - 58, cy + 56);
        ctx.lineTo(cx + 58, cy + 56);
        ctx.moveTo(cx, cy + 56 - 46);
        ctx.lineTo(cx, cy + 56 + 46);
        ctx.stroke();

        // Moving glide slope bar & lineup bar
        ctx.strokeStyle = 'rgba(255,255,255,0.8)';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(cx - 18, cy + 56 + gsOffsetPx);
        ctx.lineTo(cx + 18, cy + 56 + gsOffsetPx);
        ctx.moveTo(cx + latOffsetPx, cy + 56 - 18);
        ctx.lineTo(cx + latOffsetPx, cy + 56 + 18);
        ctx.stroke();
      }

      // 8. Left Airspeed / Throttle Tape
      const leftX = 96;
      ctx.strokeStyle = 'rgba(255,255,255,0.35)';
      ctx.fillStyle = '#000000';
      ctx.lineWidth = 1;
      ctx.fillRect(leftX - 54, cy - 16, 60, 32);
      ctx.strokeStyle = '#ffffff';
      ctx.strokeRect(leftX - 54, cy - 16, 60, 32);

      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 16px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'right';
      ctx.fillText(Math.round(ac.ias_kts).toString(), leftX - 2, cy + 6);

      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = '#a3a3a3';
      ctx.fillText('IAS KT', leftX - 2, cy - 22);

      // Moving airspeed ticks
      const iasBase = Math.floor(ac.ias_kts / 10) * 10;
      for (let v = iasBase - 30; v <= iasBase + 30; v += 10) {
        const yTick = cy - (v - ac.ias_kts) * 3.0;
        if (yTick < cy - 110 || yTick > cy + 110 || Math.abs(yTick - cy) < 20) continue;
        ctx.strokeStyle = 'rgba(255,255,255,0.45)';
        ctx.beginPath();
        ctx.moveTo(leftX + 10, yTick);
        ctx.lineTo(leftX + 18, yTick);
        ctx.stroke();
        ctx.fillStyle = '#a3a3a3';
        ctx.textAlign = 'left';
        ctx.fillText(`${v}`, leftX + 22, yTick + 3);
      }

      // AoA & Throttle readout below airspeed box
      ctx.textAlign = 'right';
      ctx.fillStyle = '#ffffff';
      ctx.font = '12px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillText(`AOA ${ac.aoa_deg.toFixed(1)}°`, leftX + 6, cy + 132);
      ctx.fillText(`THR ${Math.round(ac.throttle_pct)}%`, leftX + 6, cy + 150);

      // Throttle bar
      ctx.strokeStyle = 'rgba(255,255,255,0.35)';
      ctx.strokeRect(leftX - 54, cy + 158, 60, 6);
      ctx.fillStyle = ac.throttle_pct >= 95 ? '#ef4444' : '#ffffff';
      ctx.fillRect(leftX - 54, cy + 158, (ac.throttle_pct / 100) * 60, 6);

      // 9. Right Altitude / Hook AGL / Sink Tape
      const rightX = w - 96;
      ctx.fillStyle = '#000000';
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.fillRect(rightX - 6, cy - 16, 68, 32);
      ctx.strokeRect(rightX - 6, cy - 16, 68, 32);

      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 16px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'left';
      ctx.fillText(ac.alt_msl_m.toFixed(1), rightX + 2, cy + 6);

      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillStyle = '#a3a3a3';
      ctx.fillText('ALT MSL (m)', rightX - 6, cy - 22);

      // Moving altitude ticks
      const altBase = Math.floor(ac.alt_msl_m / 10) * 10;
      for (let a = altBase - 30; a <= altBase + 30; a += 10) {
        if (a < 0) continue;
        const yTick = cy - (a - ac.alt_msl_m) * 3.0;
        if (yTick < cy - 110 || yTick > cy + 110 || Math.abs(yTick - cy) < 20) continue;
        ctx.strokeStyle = 'rgba(255,255,255,0.45)';
        ctx.beginPath();
        ctx.moveTo(rightX - 18, yTick);
        ctx.lineTo(rightX - 10, yTick);
        ctx.stroke();
        ctx.fillStyle = '#a3a3a3';
        ctx.textAlign = 'right';
        ctx.fillText(`${a}`, rightX - 22, yTick + 3);
      }

      // Sink rate & range below altitude box
      ctx.textAlign = 'left';
      ctx.font = '12px ui-monospace, SFMono-Regular, Menlo, monospace';
      const sinkHigh = -ac.sink_rate_ms > 5.8;
      ctx.fillStyle = sinkHigh ? '#ef4444' : '#ffffff';
      ctx.fillText(`V/S ${ac.sink_rate_ms.toFixed(2)} m/s`, rightX - 10, cy + 132);
      ctx.fillStyle = '#ffffff';
      ctx.fillText(`RNG ${Math.round(ac.dist_to_td_m)} m`, rightX - 10, cy + 150);
      ctx.fillStyle = '#a3a3a3';
      ctx.fillText(`HOOK ${ac.hook_height_m.toFixed(1)} m`, rightX - 10, cy + 168);

      // 10. Top Compass Heading Tape
      const hdgY = 76;
      ctx.strokeStyle = 'rgba(255,255,255,0.35)';
      ctx.beginPath();
      ctx.moveTo(cx - 140, hdgY);
      ctx.lineTo(cx + 140, hdgY);
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.beginPath();
      ctx.moveTo(cx, hdgY + 3);
      ctx.lineTo(cx - 5, hdgY + 10);
      ctx.lineTo(cx + 5, hdgY + 10);
      ctx.closePath();
      ctx.fill();

      ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      const hdgBase = Math.floor(ac.heading_deg / 5) * 5;
      for (let d = hdgBase - 20; d <= hdgBase + 20; d += 5) {
        const diff = ((d - ac.heading_deg + 540) % 360) - 180;
        const xTick = cx + diff * 5.2;
        if (xTick < cx - 135 || xTick > cx + 135) continue;
        ctx.strokeStyle = 'rgba(255,255,255,0.5)';
        ctx.beginPath();
        ctx.moveTo(xTick, hdgY - (d % 10 === 0 ? 7 : 4));
        ctx.lineTo(xTick, hdgY);
        ctx.stroke();
        if (d % 10 === 0) {
          const norm = ((d % 360) + 360) % 360;
          ctx.fillStyle = '#e5e5e5';
          ctx.fillText(norm.toString().padStart(3, '0'), xTick, hdgY - 11);
        }
      }

      // 11. IFLOLS ("Meatball") Optical Landing System Indicator
      const boxX = 165;
      const boxY = cy - 90;
      const boxW = 66;
      const boxH = 180;
      const midY = boxY + boxH * 0.5;

      ctx.fillStyle = 'rgba(0,0,0,0.85)';
      ctx.strokeStyle = 'rgba(255,255,255,0.5)';
      ctx.lineWidth = 1;
      ctx.fillRect(boxX, boxY, boxW, boxH);
      ctx.strokeRect(boxX, boxY, boxW, boxH);

      ctx.fillStyle = '#a3a3a3';
      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.fillText('IFLOLS', boxX + boxW / 2, boxY - 8);

      // Green horizontal datum arms
      ctx.fillStyle = '#22c55e';
      ctx.fillRect(boxX + 6, midY - 3, 18, 6);
      ctx.fillRect(boxX + boxW - 24, midY - 3, 18, 6);

      // Wave-off flashing red lights if dangerously low near the carrier
      const dangerLow =
        recovery.status === 'APPROACH' &&
        ac.meatball_norm <= -0.82 &&
        ac.dist_to_td_m < 420 &&
        ac.dist_to_td_m > 0;
      const blinkOn = Math.floor(nowMs / 180) % 2 === 0;

      if (dangerLow && blinkOn) {
        ctx.fillStyle = '#ef4444';
        ctx.fillRect(boxX + 5, boxY + 12, 8, boxH - 24);
        ctx.fillRect(boxX + boxW - 13, boxY + 12, 8, boxH - 24);
        ctx.font = 'bold 14px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillText('WAVE OFF', cx, cy - 110);
      }

      // Moving amber/red meatball
      const ballTravel = boxH * 0.4;
      const ballY = midY - ac.meatball_norm * ballTravel;
      const ballColor = ac.meatball_norm < -0.7 ? '#ef4444' : '#f59e0b';
      ctx.fillStyle = ballColor;
      ctx.beginPath();
      ctx.arc(boxX + boxW / 2, ballY, 8.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.fillStyle = '#e5e5e5';
      ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.fillText(`${ac.gs_dev_m >= 0 ? '+' : ''}${ac.gs_dev_m.toFixed(1)} m`, boxX + boxW / 2, boxY + boxH + 14);
// Live Predictive Deck-Motion Compensation (DMC) indicator when ACLS is active
      if (pkt.acls_enabled && pkt.acls_diag && recovery.status === 'APPROACH') {
        const d = pkt.acls_diag;
        const isComp = pkt.acls_mode === 'COMP';
        ctx.fillStyle = isComp ? '#ffffff' : '#737373';
        ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        ctx.fillText(
          isComp
            ? `DMC ${d.z_comp_m >= 0 ? '+' : ''}${d.z_comp_m.toFixed(2)}m`
            : 'ACLS BASE',
          boxX + boxW / 2,
          boxY + boxH + 30,
        );
        ctx.fillStyle = '#a3a3a3';
        ctx.fillText(
          `TD ${d.pred_td_offset_m >= 0 ? '+' : ''}${d.pred_td_offset_m.toFixed(1)}m`,
          boxX + boxW / 2,
          boxY + boxH + 44,
        );
      }
      rafId = window.requestAnimationFrame(render);
    };

    rafId = window.requestAnimationFrame(render);
    return () => {
      window.cancelAnimationFrame(rafId);
      window.removeEventListener('resize', resize);
    };
  }, [telemetryRef]);

  return (
    <canvas
      ref={canvasRef}
      style={{
        position: 'absolute',
        inset: 0,
        width: '100%',
        height: '100%',
        display: 'block',
      }}
    />
  );
}