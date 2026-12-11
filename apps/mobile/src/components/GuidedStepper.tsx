import React, { useEffect, useState } from 'react';
import { View, Text, TextInput, TouchableOpacity, StyleSheet } from 'react-native';
import { theme } from '../theme';
import type { MazeConfig } from '../logic/types';
import { HEADING_ARROWS, MAZE_LIMITS, MAZE_PRESETS, nextPlacement, validateMazeForm } from '../logic/setupLogic';

/** Owner setup (2026-12-09): maze size, tap the car's square (no walls shown), then a mission. No ARM/DISARM. */
export interface GuidedStepperProps {
  hasPlacedRobot: boolean;
  stage: string;
  rows: number;
  cols: number;
  mazeConfig: MazeConfig;
  onSaveMaze: (cfg: MazeConfig) => void;
  isSavingMaze: boolean;
  mazeMsg: string;
  placeRow: number;
  placeCol: number;
  placeHeading: number;
  placePicked: boolean;
  onPick: (row: number, col: number, heading: number) => void;
  onPlaceRobot: () => void;
  placeMsg: string;
  isPlacing: boolean;
}

const RUNNING = ['SCANNING', 'ESCAPING', 'NAVIGATING', 'EXPLORING', 'RETURNING', 'SPEED_RUN', 'RECONNECTING'];
const FACING = ['North', 'East', 'South', 'West'];

const Step: React.FC<{ n: number; title: string; sub: string; done: boolean; active: boolean; testID: string }> = ({
  n, title, sub, done, active, testID,
}) => (
  <View testID={testID} style={[styles.stepPill, active && styles.stepPillActive, done && styles.stepPillDone]}>
    <View style={[styles.stepBadge, active && styles.stepBadgeActive, done && styles.stepBadgeDone]}>
      <Text style={styles.stepBadgeText}>{done ? '✓' : String(n)}</Text>
    </View>
    <Text style={[styles.stepTitle, active && styles.stepTitleActive]} numberOfLines={1}>{title}</Text>
    <Text style={styles.stepSubtitle} numberOfLines={1}>{sub}</Text>
  </View>
);

const NumberField: React.FC<{ label: string; value: number; onChange: (v: number) => void; testID: string }> = ({
  label, value, onChange, testID,
}) => (
  <View style={styles.field}>
    <Text style={styles.fieldLabel}>{label}</Text>
    <TextInput
      testID={testID}
      style={styles.input}
      keyboardType="number-pad"
      value={Number.isFinite(value) ? String(value) : ''}
      onChangeText={(t) => onChange(t.trim() === '' ? NaN : Number(t))}
      accessibilityLabel={label}
    />
  </View>
);

export const GuidedStepper: React.FC<GuidedStepperProps> = ({
  hasPlacedRobot,
  stage,
  rows,
  cols,
  mazeConfig,
  onSaveMaze,
  isSavingMaze,
  mazeMsg,
  placeRow,
  placeCol,
  placeHeading,
  placePicked,
  onPick,
  onPlaceRobot,
  placeMsg,
  isPlacing,
}) => {
  const [form, setForm] = useState({
    rows: mazeConfig.rows, cols: mazeConfig.cols, innerMm: mazeConfig.inner_mm, wallMm: mazeConfig.wall_mm,
  });
  useEffect(() => {
    setForm({ rows: mazeConfig.rows, cols: mazeConfig.cols, innerMm: Math.round(mazeConfig.inner_mm), wallMm: Math.round(mazeConfig.wall_mm) });
  }, [mazeConfig.rows, mazeConfig.cols, mazeConfig.inner_mm, mazeConfig.wall_mm]);
  const formError = validateMazeForm(form);
  const running = RUNNING.includes((stage || '').toUpperCase());
  const cellPx = Math.max(24, Math.min(44, Math.floor(300 / Math.max(rows, cols, 1))));

  const tap = (row: number, col: number) => {
    const next = nextPlacement({ row: placeRow, col: placeCol, heading: placeHeading, picked: placePicked }, row, col);
    onPick(next.row, next.col, next.heading);
  };

  return (
    <View testID="guided-stepper" style={styles.container}>
      <View style={styles.stepsRow}>
        <Step n={1} testID="step-maze" title="Maze" sub={`${rows} x ${cols}`} done active={false} />
        <Step n={2} testID="step-place-robot" title="Place car" sub={hasPlacedRobot ? 'Placed' : 'Next'} done={hasPlacedRobot} active={!hasPlacedRobot} />
        <Step n={3} testID="step-choose-mode" title="Mission" sub={running ? 'Running' : hasPlacedRobot ? 'Next' : 'Waiting'} done={running} active={hasPlacedRobot && !running} />
      </View>

      {/* 1. Maze size and cell size */}
      <View testID="maze-setup" style={styles.card}>
        <Text style={styles.cardTitle}>1. YOUR MAZE</Text>
        <View style={styles.row}>
          {MAZE_PRESETS.map((n) => {
            const on = form.rows === n && form.cols === n;
            return (
              <TouchableOpacity
                key={n}
                testID={`maze-preset-${n}`}
                accessibilityRole="button"
                accessibilityState={{ selected: on }}
                onPress={() => setForm({ ...form, rows: n, cols: n })}
                style={[styles.chip, on && styles.chipOn]}
              >
                <Text style={styles.chipText}>{n} x {n}</Text>
              </TouchableOpacity>
            );
          })}
        </View>
        <View style={styles.row}>
          <NumberField label="Rows" testID="maze-rows" value={form.rows} onChange={(v) => setForm({ ...form, rows: v })} />
          <NumberField label="Columns" testID="maze-cols" value={form.cols} onChange={(v) => setForm({ ...form, cols: v })} />
          <NumberField label="Cell inside mm" testID="maze-inner" value={form.innerMm} onChange={(v) => setForm({ ...form, innerMm: v })} />
          <NumberField label="Wall mm" testID="maze-wall" value={form.wallMm} onChange={(v) => setForm({ ...form, wallMm: v })} />
        </View>
        <Text style={styles.hint}>
          {formError || `One cell = ${form.innerMm + form.wallMm} mm (limits: ${MAZE_LIMITS.minCells}-${MAZE_LIMITS.maxCells} cells, ${MAZE_LIMITS.minInnerMm}-${MAZE_LIMITS.maxInnerMm} mm inside)`}
        </Text>
        <TouchableOpacity
          testID="btn-save-maze"
          accessibilityRole="button"
          disabled={isSavingMaze || formError !== '' || running}
          onPress={() => onSaveMaze({ rows: form.rows, cols: form.cols, inner_mm: form.innerMm, wall_mm: form.wallMm })}
          style={[styles.primaryBtn, (formError !== '' || running) && styles.btnDisabled]}
        >
          <Text style={styles.primaryBtnText}>{isSavingMaze ? 'SAVING...' : 'SAVE MAZE'}</Text>
        </TouchableOpacity>
        {mazeMsg ? <Text testID="maze-msg" style={styles.okText}>{mazeMsg}</Text> : null}
      </View>

      {/* 2. Tap the car's square: empty grid, no walls, north at the top */}
      <View testID="place-robot" style={styles.card}>
        <Text style={styles.cardTitle}>2. TAP WHERE THE CAR IS</Text>
        <Text style={styles.hint}>Tap a square. Tap it again to turn the arrow to where the car faces.</Text>
        <View testID="place-grid" style={styles.grid}>
          {Array.from({ length: rows }, (_, i) => rows - 1 - i).map((row) => (
            <View key={row} style={styles.gridRow}>
              {Array.from({ length: cols }, (_, col) => {
                const here = placePicked && row === placeRow && col === placeCol;
                return (
                  <TouchableOpacity
                    key={col}
                    testID={`place-cell-${row}-${col}`}
                    accessibilityRole="button"
                    accessibilityLabel={`row ${row}, column ${col}`}
                    accessibilityState={{ selected: here }}
                    onPress={() => tap(row, col)}
                    style={[styles.cell, { width: cellPx, height: cellPx }, here && styles.cellOn]}
                  >
                    <Text style={[styles.arrow, { fontSize: Math.round(cellPx * 0.55) }]}>
                      {here ? HEADING_ARROWS[placeHeading] : ''}
                    </Text>
                  </TouchableOpacity>
                );
              })}
            </View>
          ))}
        </View>
        <Text testID="place-summary" style={styles.hint}>
          {placePicked ? `Row ${placeRow}, column ${placeCol}, facing ${FACING[placeHeading]}` : 'Tap a square first'}
        </Text>
        <TouchableOpacity
          testID="btn-place-robot"
          accessibilityRole="button"
          disabled={isPlacing || !placePicked}
          onPress={onPlaceRobot}
          style={[styles.primaryBtn, !placePicked && styles.btnDisabled]}
        >
          <Text style={styles.primaryBtnText}>{isPlacing ? 'SAVING...' : 'SET CAR HERE'}</Text>
        </TouchableOpacity>
        {placeMsg ? <Text testID="place-robot-msg" style={styles.okText}>{placeMsg}</Text> : null}
        <Text style={styles.hint}>Then pick a mission. The car starts by itself and remembers where it is.</Text>
      </View>
    </View>
  );
};

const styles = StyleSheet.create({
  container: { marginVertical: 6, gap: 10 },
  stepsRow: { flexDirection: 'row', justifyContent: 'space-between', gap: 4 },
  stepPill: {
    flex: 1,
    alignItems: 'center',
    gap: 3,
    paddingVertical: 6,
    paddingHorizontal: 2,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1.5,
    borderColor: theme.colors.borderSubtle,
  },
  stepPillActive: { borderColor: theme.colors.primary, backgroundColor: theme.colors.primarySubtle },
  stepPillDone: { borderColor: theme.colors.success, backgroundColor: theme.colors.successBg },
  stepBadge: { width: 20, height: 20, borderRadius: 10, backgroundColor: theme.colors.borderSubtle, justifyContent: 'center', alignItems: 'center' },
  stepBadgeActive: { backgroundColor: theme.colors.primary },
  stepBadgeDone: { backgroundColor: theme.colors.success },
  stepBadgeText: { fontSize: 10, fontWeight: '700', color: '#090d16' },
  stepTitle: { fontSize: 11, fontWeight: '700', color: theme.colors.textMuted, textAlign: 'center' },
  stepTitleActive: { color: theme.colors.textMain, fontWeight: '800' },
  stepSubtitle: { fontSize: 9, color: theme.colors.textDim, textAlign: 'center' },
  card: {
    padding: 12,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.bgCard,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    gap: 10,
  },
  cardTitle: { fontSize: 13, fontWeight: '700', color: theme.colors.textMain },
  row: { flexDirection: 'row', flexWrap: 'wrap', gap: 8 },
  chip: {
    minHeight: 36,
    paddingHorizontal: 12,
    justifyContent: 'center',
    borderRadius: theme.radius.sm,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    backgroundColor: theme.colors.bgSurface,
  },
  chipOn: { borderColor: theme.colors.primary, backgroundColor: theme.colors.primarySubtle },
  chipText: { color: theme.colors.textMain, fontWeight: '700', fontSize: 12 },
  field: { gap: 4, minWidth: 70 },
  fieldLabel: { fontSize: 11, color: theme.colors.textMuted },
  input: {
    minHeight: 40,
    minWidth: 70,
    paddingHorizontal: 8,
    borderRadius: theme.radius.sm,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    backgroundColor: theme.colors.bgSurface,
    color: theme.colors.textMain,
    fontSize: 14,
    textAlign: 'center',
  },
  hint: { fontSize: 12, color: theme.colors.textDim },
  okText: { fontSize: 12, fontWeight: '600', color: theme.colors.success },
  primaryBtn: {
    minHeight: 44,
    borderRadius: theme.radius.sm,
    backgroundColor: theme.colors.primary,
    alignItems: 'center',
    justifyContent: 'center',
  },
  btnDisabled: { opacity: 0.5 },
  primaryBtnText: { color: '#090d16', fontWeight: '800', fontSize: 14 },
  grid: { alignSelf: 'center', gap: 3 },
  gridRow: { flexDirection: 'row', gap: 3 },
  cell: {
    borderRadius: 4,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    backgroundColor: theme.colors.bgSurface,
    alignItems: 'center',
    justifyContent: 'center',
  },
  cellOn: { backgroundColor: theme.colors.primary, borderColor: theme.colors.primary },
  arrow: { color: '#090d16', fontWeight: '800' },
});
