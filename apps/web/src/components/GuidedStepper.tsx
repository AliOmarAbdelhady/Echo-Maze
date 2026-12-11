import React, { useEffect, useState } from 'react';
import { Check, Grid3x3, MapPin } from 'lucide-react';
import { useI18n } from '../i18n';
import { HEADING_ARROWS, MAZE_LIMITS, MAZE_PRESETS, nextPlacement, validateMazeForm } from '../setupLogic';

export interface MazeForm {
  rows: number;
  cols: number;
  innerMm: number;
  wallMm: number;
}

interface GuidedStepperProps {
  hasPlacedRobot: boolean;
  stage: string;
  maze: MazeForm;
  onSaveMaze: (maze: MazeForm) => void;
  isSavingMaze?: boolean;
  mazeMsg: string;
  placeRow: number;
  setPlaceRow: (val: number) => void;
  placeCol: number;
  setPlaceCol: (val: number) => void;
  placeHeading: number;
  setPlaceHeading: (val: number) => void;
  placePicked: boolean;
  setPlacePicked: (val: boolean) => void;
  onPlaceRobot: () => void;
  placeMsg: string;
  isPlacing?: boolean;
}

const RUNNING = ['SCANNING', 'ESCAPING', 'NAVIGATING', 'EXPLORING', 'RETURNING', 'SPEED_RUN', 'RECONNECTING'];

const inputStyle: React.CSSProperties = {
  width: 64,
  minHeight: 34,
  padding: '4px 6px',
  borderRadius: 'var(--radius-sm)',
  backgroundColor: 'var(--color-bg-surface)',
  border: '1px solid var(--color-border-subtle)',
  color: 'var(--color-text-main)',
  fontSize: 13,
  textAlign: 'center',
};

const primaryButton = (busy: boolean): React.CSSProperties => ({
  minHeight: 38,
  padding: '6px 14px',
  borderRadius: 'var(--radius-sm)',
  fontWeight: 700,
  fontSize: 13,
  backgroundColor: 'var(--color-primary)',
  color: '#090d16',
  border: 'none',
  cursor: busy ? 'wait' : 'pointer',
});

const sectionStyle: React.CSSProperties = {
  display: 'flex',
  flexDirection: 'column',
  gap: 10,
  padding: '10px 14px',
  backgroundColor: 'var(--color-bg-card)',
  border: '1px solid var(--color-border-subtle)',
  borderRadius: 'var(--radius-sm)',
  fontSize: 13,
};

const StepPill: React.FC<{ n: number; label: string; sub: string; done: boolean; active: boolean; testId: string }> = ({
  n, label, sub, done, active, testId,
}) => (
  <div
    data-testid={testId}
    style={{
      display: 'flex',
      alignItems: 'center',
      gap: 10,
      padding: '8px 12px',
      borderRadius: 'var(--radius-sm)',
      backgroundColor: active ? 'var(--color-primary-subtle)' : done ? 'var(--color-success-bg)' : 'var(--color-bg-card)',
      border: `1.5px solid ${active ? 'var(--color-primary)' : done ? 'var(--color-success)' : 'var(--color-border-subtle)'}`,
    }}
  >
    <div
      style={{
        width: 26,
        height: 26,
        borderRadius: '50%',
        display: 'flex',
        alignItems: 'center',
        justifyContent: 'center',
        fontWeight: 700,
        fontSize: 12,
        backgroundColor: done ? 'var(--color-success)' : active ? 'var(--color-primary)' : 'var(--color-border-subtle)',
        color: '#090d16',
      }}
    >
      {done ? <Check size={16} strokeWidth={3} /> : n}
    </div>
    <div>
      <div style={{ fontSize: 13, fontWeight: active ? 700 : 600, color: active ? 'var(--color-primary)' : done ? 'var(--color-success)' : 'var(--color-text-muted)' }}>
        {label}
      </div>
      <div style={{ fontSize: 11, color: 'var(--color-text-dim)' }}>{sub}</div>
    </div>
  </div>
);

/** Owner setup (2026-12-09): maze size, tap the car's square (no walls shown), then a mission. No ARM/DISARM. */
export const GuidedStepper: React.FC<GuidedStepperProps> = ({
  hasPlacedRobot,
  stage,
  maze,
  onSaveMaze,
  isSavingMaze = false,
  mazeMsg,
  placeRow,
  setPlaceRow,
  placeCol,
  setPlaceCol,
  placeHeading,
  setPlaceHeading,
  placePicked,
  setPlacePicked,
  onPlaceRobot,
  placeMsg,
  isPlacing = false,
}) => {
  const { t } = useI18n();
  const [form, setForm] = useState<MazeForm>(maze);
  useEffect(() => setForm(maze), [maze.rows, maze.cols, maze.innerMm, maze.wallMm]);
  const formError = validateMazeForm(form);
  const running = RUNNING.includes(stage);
  const facingNames = [t('stepper.north'), t('stepper.east'), t('stepper.south'), t('stepper.west')];

  const cellPx = Math.max(22, Math.min(48, Math.floor(320 / Math.max(maze.rows, maze.cols))));
  const tapCell = (row: number, col: number) => {
    const next = nextPlacement({ row: placeRow, col: placeCol, heading: placeHeading, picked: placePicked }, row, col);
    setPlaceRow(next.row);
    setPlaceCol(next.col);
    setPlaceHeading(next.heading);
    setPlacePicked(true);
  };

  const setField = (key: keyof MazeForm) => (e: React.ChangeEvent<HTMLInputElement>) =>
    setForm({ ...form, [key]: Number(e.target.value) });

  return (
    <div
      data-testid="guided-stepper"
      style={{
        display: 'flex',
        flexDirection: 'column',
        gap: 12,
        backgroundColor: 'var(--color-bg-surface)',
        border: '1px solid var(--color-border)',
        borderRadius: 'var(--radius-md)',
        padding: '12px 16px',
      }}
    >
      <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(160px, 1fr))', gap: 10 }}>
        <StepPill n={1} testId="step-maze" label={t('stepper.mazeStep')} sub={`${maze.rows} x ${maze.cols}`} done active={false} />
        <StepPill
          n={2}
          testId="step-place-robot"
          label={t('stepper.placeRobot')}
          sub={hasPlacedRobot ? t('stepper.positionConfirmed') : t('stepper.nextValidStep')}
          done={hasPlacedRobot}
          active={!hasPlacedRobot}
        />
        <StepPill
          n={3}
          testId="step-choose-mode"
          label={t('stepper.chooseMode')}
          sub={running ? t('stepper.modeActive') : hasPlacedRobot ? t('stepper.nextValidStep') : t('stepper.standby')}
          done={running}
          active={hasPlacedRobot && !running}
        />
      </div>

      <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(280px, 1fr))', gap: 12 }}>
        {/* 1. Maze size and cell size */}
        <div data-testid="maze-setup" style={sectionStyle}>
          <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontWeight: 700, color: 'var(--color-text-main)' }}>
            <Grid3x3 size={16} color="var(--color-primary)" />
            <span>{t('stepper.mazeTitle')}</span>
          </div>
          <div style={{ display: 'flex', gap: 6, flexWrap: 'wrap' }}>
            {MAZE_PRESETS.map((n) => (
              <button
                key={n}
                type="button"
                data-testid={`maze-preset-${n}`}
                onClick={() => setForm({ ...form, rows: n, cols: n })}
                style={{
                  minHeight: 32,
                  padding: '4px 10px',
                  borderRadius: 'var(--radius-sm)',
                  fontWeight: 700,
                  fontSize: 12,
                  cursor: 'pointer',
                  backgroundColor: form.rows === n && form.cols === n ? 'var(--color-primary-subtle)' : 'var(--color-bg-surface)',
                  border: `1px solid ${form.rows === n && form.cols === n ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
                  color: 'var(--color-text-main)',
                }}
              >
                {n} x {n}
              </button>
            ))}
          </div>
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: 10, color: 'var(--color-text-muted)' }}>
            <label style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              {t('stepper.rows')}
              <input data-testid="maze-rows" type="number" min={MAZE_LIMITS.minCells} max={MAZE_LIMITS.maxCells} value={form.rows} onChange={setField('rows')} style={inputStyle} />
            </label>
            <label style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              {t('stepper.cols')}
              <input data-testid="maze-cols" type="number" min={MAZE_LIMITS.minCells} max={MAZE_LIMITS.maxCells} value={form.cols} onChange={setField('cols')} style={inputStyle} />
            </label>
            <label style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              {t('stepper.cellInside')}
              <input data-testid="maze-inner" type="number" min={MAZE_LIMITS.minInnerMm} max={MAZE_LIMITS.maxInnerMm} value={form.innerMm} onChange={setField('innerMm')} style={inputStyle} />
            </label>
            <label style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
              {t('stepper.wall')}
              <input data-testid="maze-wall" type="number" min={MAZE_LIMITS.minWallMm} max={MAZE_LIMITS.maxWallMm} value={form.wallMm} onChange={setField('wallMm')} style={inputStyle} />
            </label>
          </div>
          <div style={{ display: 'flex', alignItems: 'center', gap: 10, flexWrap: 'wrap' }}>
            <button
              type="button"
              data-testid="btn-save-maze"
              disabled={isSavingMaze || formError !== '' || running}
              onClick={() => onSaveMaze(form)}
              style={{ ...primaryButton(isSavingMaze), opacity: formError || running ? 0.5 : 1 }}
            >
              {isSavingMaze ? t('stepper.savingMaze') : t('stepper.saveMaze')}
            </button>
            <span style={{ color: 'var(--color-text-dim)', fontSize: 12 }}>
              {formError || t('stepper.cellPitch', { pitch: form.innerMm + form.wallMm })}
            </span>
          </div>
          {mazeMsg && <span data-testid="maze-msg" style={{ color: 'var(--color-success)', fontWeight: 600 }}>{mazeMsg}</span>}
        </div>

        {/* 2. Tap the car's square: an empty grid, no walls (north at the top) */}
        <div data-testid="place-robot" style={sectionStyle}>
          <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontWeight: 700, color: 'var(--color-text-main)' }}>
            <MapPin size={16} color="var(--color-primary)" />
            <span>{t('stepper.placePanelTitle')}</span>
          </div>
          <span style={{ color: 'var(--color-text-dim)', fontSize: 12 }}>{t('stepper.placeHint')}</span>
          <div
            data-testid="place-grid"
            role="grid"
            style={{
              display: 'grid',
              gridTemplateColumns: `repeat(${maze.cols}, ${cellPx}px)`,
              gap: 3,
              alignSelf: 'center',
            }}
          >
            {Array.from({ length: maze.rows }, (_, i) => maze.rows - 1 - i).map((row) =>
              Array.from({ length: maze.cols }, (_, col) => {
                const here = placePicked && row === placeRow && col === placeCol;
                return (
                  <button
                    key={`${row}-${col}`}
                    type="button"
                    role="gridcell"
                    data-testid={`place-cell-${row}-${col}`}
                    aria-label={t('stepper.cellLabel', { row, col, facing: facingNames[placeHeading] })}
                    aria-pressed={here}
                    onClick={() => tapCell(row, col)}
                    style={{
                      width: cellPx,
                      height: cellPx,
                      padding: 0,
                      borderRadius: 4,
                      cursor: 'pointer',
                      fontSize: Math.round(cellPx * 0.55),
                      fontWeight: 800,
                      lineHeight: 1,
                      backgroundColor: here ? 'var(--color-primary)' : 'var(--color-bg-surface)',
                      color: '#090d16',
                      border: `1px solid ${here ? 'var(--color-primary)' : 'var(--color-border-subtle)'}`,
                    }}
                  >
                    {here ? HEADING_ARROWS[placeHeading] : ''}
                  </button>
                );
              }),
            )}
          </div>
          <div style={{ display: 'flex', alignItems: 'center', gap: 10, flexWrap: 'wrap' }}>
            <button
              type="button"
              data-testid="btn-place-robot"
              onClick={onPlaceRobot}
              disabled={isPlacing || !placePicked}
              style={{ ...primaryButton(isPlacing), opacity: placePicked ? 1 : 0.5 }}
            >
              {isPlacing ? t('stepper.placing') : t('stepper.placeButton')}
            </button>
            <span style={{ color: 'var(--color-text-muted)', fontSize: 12 }}>
              {placePicked
                ? t('stepper.cellLabel', { row: placeRow, col: placeCol, facing: facingNames[placeHeading] })
                : t('stepper.noCellPicked')}
            </span>
          </div>
          {placeMsg && (
            <span data-testid="place-robot-msg" style={{ color: 'var(--color-success)', fontWeight: 600 }}>
              {placeMsg}
            </span>
          )}
          <span style={{ color: 'var(--color-text-dim)', fontSize: 12 }}>{t('stepper.autoArmNote')}</span>
        </div>
      </div>
    </div>
  );
};
