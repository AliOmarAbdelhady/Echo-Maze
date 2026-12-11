declare const process: any;
declare const __dirname: string;
import React from 'react';
import { render, fireEvent, waitFor, act, within } from '@testing-library/react-native';
import { ModeCards } from '../../src/components/ModeCards';
import { GuidedStepper } from '../../src/components/GuidedStepper';
import { StatusBanner } from '../../src/components/StatusBanner';
import { Dpad } from '../../src/components/Dpad';
import { MapLegend } from '../../src/components/MapLegend';
import { AdvancedDrawer } from '../../src/components/AdvancedDrawer';
import { MazeMap } from '../../src/components/MazeMap';
import { theme } from '../../src/theme';

describe('MOBILE-UI Component Suite', () => {
  describe('ModeCards', () => {
    it('shows scan preemption progress and locks duplicate mode taps only while request is pending', () => {
      const onEscape = jest.fn();
      const screen = render(
        <ModeCards
          currentMode="SCAN"
          stage="SCANNING"
          isReady={true}
          selectedCell={{ row: 1, col: 2 }}
          onEscape={onEscape}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          pendingMode="ESCAPE"
        />,
      );
      expect(screen.getByText('Stopping scan, then starting escape...')).toBeTruthy();
      fireEvent.press(screen.getByLabelText('ESCAPE'));
      expect(onEscape).not.toHaveBeenCalled();
    });
    it('renders all four mode cards including Scan the maze', () => {
      const onEscape = jest.fn();
      const onManual = jest.fn();
      const onAuto = jest.fn();
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          isReady={true}
          selectedCell={{ row: 3, col: 4 }}
          onEscape={onEscape}
          onManual={onManual}
          onAutonomousGo={onAuto}
          onScanStart={onScanStart}
          onScanStop={onScanStop}
        />,
      );

      expect(screen.getByTestId('card-escape')).toBeTruthy();
      expect(screen.getByTestId('card-scan')).toBeTruthy();
      expect(screen.getByTestId('card-manual')).toBeTruthy();
      expect(screen.getByTestId('card-autonomous')).toBeTruthy();

      expect(screen.getByTestId('btn-scan')).toBeTruthy();
      expect(screen.getByTestId('btn-stop-scan')).toBeTruthy();
      expect(screen.getByTestId('scan-progress')).toBeTruthy();
    });

    it('handles Scan card in IDLE state: Start scan enabled, Stop scan disabled', () => {
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          stage="IDLE"
          isReady={true}
          selectedCell={null}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={onScanStart}
          onScanStop={onScanStop}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      const btnStop = screen.getByTestId('btn-stop-scan');

      expect(btnScan.props.accessibilityLabel).toBe('Start scan');
      expect(btnScan.props.accessibilityState.disabled).toBe(false);
      expect(btnStop.props.accessibilityState.disabled).toBe(true);

      fireEvent.press(btnScan);
      expect(onScanStart).toHaveBeenCalledTimes(1);

      fireEvent.press(btnStop);
      expect(onScanStop).not.toHaveBeenCalled();
    });

    it('handles Scan card in SCANNING state: Stop scan enabled, Start scan disabled, progress shown', () => {
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="SCAN"
          stage="SCANNING"
          isReady={true}
          selectedCell={null}
          scan={{
            coverage_pct: 40,
            frontier_count: 6,
            reachable_cells: 12,
            surveyed_cells: 5,
            known_edges: 18,
            wall_edges: 8,
          }}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={onScanStart}
          onScanStop={onScanStop}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      const btnStop = screen.getByTestId('btn-stop-scan');
      const progress = screen.getByTestId('scan-progress');

      expect(btnScan.props.accessibilityState.disabled).toBe(true);
      expect(btnStop.props.accessibilityState.disabled).toBe(false);
      expect(progress).toBeTruthy();
      expect(within(progress).getByText(/Coverage: 40%/)).toBeTruthy();
      expect(within(progress).getByText(/Frontiers: 6/)).toBeTruthy();
      expect(within(progress).getByText(/8 walls/)).toBeTruthy();

      fireEvent.press(btnStop);
      expect(onScanStop).toHaveBeenCalledTimes(1);
    });

    it('handles Scan card in SCAN_STOPPING state: shows Stopping… and disables buttons', () => {
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="SCAN"
          stage="SCAN_STOPPING"
          isReady={true}
          selectedCell={null}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={onScanStart}
          onScanStop={onScanStop}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      const btnStop = screen.getByTestId('btn-stop-scan');

      expect(btnScan.props.accessibilityLabel).toBe('Stopping…');
      expect(btnScan.props.accessibilityState.disabled).toBe(true);
      expect(btnStop.props.accessibilityState.disabled).toBe(true);
    });

    it('handles Scan card in SCAN_PAUSED state: shows Resume scan and enables button', () => {
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="SCAN"
          stage="SCAN_PAUSED"
          isReady={true}
          selectedCell={null}
          scan={{
            coverage_pct: 40,
            frontier_count: 6,
            reachable_cells: 12,
            surveyed_cells: 5,
            known_edges: 18,
            wall_edges: 8,
          }}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={onScanStart}
          onScanStop={onScanStop}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      const btnStop = screen.getByTestId('btn-stop-scan');

      expect(btnScan.props.accessibilityLabel).toBe('Resume scan');
      expect(btnScan.props.accessibilityState.disabled).toBe(false);
      expect(btnStop.props.accessibilityState.disabled).toBe(true);

      fireEvent.press(btnScan);
      expect(onScanStart).toHaveBeenCalledTimes(1);
    });

    it('disables Scan buttons when robot is DISARMED', () => {
      const onScanStart = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          stage="IDLE"
          isReady={false}
          selectedCell={null}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={onScanStart}
          onScanStop={jest.fn()}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      expect(btnScan.props.accessibilityState.disabled).toBe(true);
      fireEvent.press(btnScan);
      expect(onScanStart).not.toHaveBeenCalled();
    });

    it('verifies that buttons maintain >= 44pt touch target and clearance styling', () => {
      const screen = render(
        <ModeCards
          currentMode="SCAN"
          stage="SCAN_PAUSED"
          isReady={true}
          selectedCell={null}
          scan={{
            coverage_pct: 40,
            frontier_count: 6,
            reachable_cells: 12,
            surveyed_cells: 5,
            known_edges: 18,
            wall_edges: 8,
          }}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={jest.fn()}
          onScanStart={jest.fn()}
          onScanStop={jest.fn()}
        />,
      );

      const btnScan = screen.getByTestId('btn-scan');
      const btnStop = screen.getByTestId('btn-stop-scan');

      const btnScanStyle = Object.assign({}, ...[btnScan.props.style].flat());
      const btnStopStyle = Object.assign({}, ...[btnStop.props.style].flat());
      expect(btnScanStyle.minHeight).toBe(44);
      expect(btnStopStyle.minHeight).toBe(44);
    });

    it('renders all three mode cards and fires mode callbacks', () => {
      const onEscape = jest.fn();
      const onManual = jest.fn();
      const onAuto = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          isReady={true}
          selectedCell={{ row: 3, col: 4 }}
          onEscape={onEscape}
          onManual={onManual}
          onAutonomousGo={onAuto}
        />,
      );

      expect(screen.getByTestId('card-escape')).toBeTruthy();
      expect(screen.getByTestId('card-manual')).toBeTruthy();
      expect(screen.getByTestId('card-autonomous')).toBeTruthy();

      fireEvent.press(screen.getByLabelText('ESCAPE'));
      expect(onEscape).toHaveBeenCalledTimes(1);

      fireEvent.press(screen.getByLabelText('MANUAL'));
      expect(onManual).toHaveBeenCalledTimes(1);

      fireEvent.press(screen.getByLabelText('AUTONOMOUS'));
      expect(onAuto).toHaveBeenCalledTimes(1);
    });

    it('keeps Go to cell available when no cell is selected so it can give inline guidance', () => {
      const onAuto = jest.fn();
      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          isReady={true}
          selectedCell={null}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={onAuto}
        />,
      );

      const btn = screen.getByLabelText('AUTONOMOUS');
      expect(btn.props.accessibilityState.disabled).toBe(false);
      fireEvent.press(btn);
      expect(onAuto).toHaveBeenCalledTimes(1);
    });
  });

  describe('GuidedStepper (owner setup 2026-12-09: maze size, tap-to-place, no ARM)', () => {
    const base = {
      hasPlacedRobot: false,
      stage: 'IDLE',
      rows: 4,
      cols: 3,
      mazeConfig: { rows: 4, cols: 3, inner_mm: 350, wall_mm: 15 },
      isSavingMaze: false,
      mazeMsg: '',
      placeRow: 0,
      placeCol: 0,
      placeHeading: 0,
      placePicked: false,
      placeMsg: '',
      isPlacing: false,
    };

    it('shows an empty rows x cols grid with no ARM step or button', () => {
      const screen = render(<GuidedStepper {...base} onSaveMaze={jest.fn()} onPick={jest.fn()} onPlaceRobot={jest.fn()} />);
      expect(screen.getByTestId('step-maze')).toBeTruthy();
      expect(screen.getByTestId('step-place-robot')).toBeTruthy();
      expect(screen.getByTestId('step-choose-mode')).toBeTruthy();
      expect(screen.queryByTestId('step-arm-motors')).toBeNull();
      expect(screen.queryByTestId('btn-arm')).toBeNull();
      expect(screen.getByTestId('place-cell-3-2')).toBeTruthy();
      expect(screen.queryByTestId('place-cell-4-0')).toBeNull();
      expect(screen.queryByTestId('place-cell-0-3')).toBeNull();
      expect(screen.getByTestId('btn-place-robot').props.accessibilityState.disabled).toBe(true);
    });

    it('first tap picks a square, the next tap on it turns the car clockwise', () => {
      const onPick = jest.fn();
      const screen = render(<GuidedStepper {...base} onSaveMaze={jest.fn()} onPick={onPick} onPlaceRobot={jest.fn()} />);
      fireEvent.press(screen.getByTestId('place-cell-2-1'));
      expect(onPick).toHaveBeenLastCalledWith(2, 1, 0);
      screen.rerender(<GuidedStepper {...base} placeRow={2} placeCol={1} placePicked onSaveMaze={jest.fn()} onPick={onPick} onPlaceRobot={jest.fn()} />);
      fireEvent.press(screen.getByTestId('place-cell-2-1'));
      expect(onPick).toHaveBeenLastCalledWith(2, 1, 1);
      expect(screen.getByTestId('place-summary').props.children).toBe('Row 2, column 1, facing North');
    });

    it('SET CAR HERE places the picked square', () => {
      const onPlace = jest.fn();
      const screen = render(
        <GuidedStepper {...base} placeRow={1} placeCol={2} placeHeading={2} placePicked placeMsg="Placed OK"
          onSaveMaze={jest.fn()} onPick={jest.fn()} onPlaceRobot={onPlace} />,
      );
      fireEvent.press(screen.getByTestId('btn-place-robot'));
      expect(onPlace).toHaveBeenCalledTimes(1);
      expect(screen.getByTestId('place-robot-msg').props.children).toBe('Placed OK');
    });

    it('maze form: presets and cell size are saved together; bad values cannot be saved', () => {
      const onSave = jest.fn();
      const screen = render(<GuidedStepper {...base} onSaveMaze={onSave} onPick={jest.fn()} onPlaceRobot={jest.fn()} />);
      fireEvent.press(screen.getByTestId('maze-preset-6'));
      fireEvent.changeText(screen.getByTestId('maze-inner'), '400');
      fireEvent.changeText(screen.getByTestId('maze-wall'), '12');
      fireEvent.press(screen.getByTestId('btn-save-maze'));
      expect(onSave).toHaveBeenCalledWith({ rows: 6, cols: 6, inner_mm: 400, wall_mm: 12 });
      fireEvent.changeText(screen.getByTestId('maze-inner'), '200');
      expect(screen.getByTestId('btn-save-maze').props.accessibilityState?.disabled ?? screen.getByTestId('btn-save-maze').props.disabled).toBe(true);
    });

    it('maze cannot be changed during a mission', () => {
      const screen = render(<GuidedStepper {...base} stage="SCANNING" onSaveMaze={jest.fn()} onPick={jest.fn()} onPlaceRobot={jest.fn()} />);
      expect(screen.getByTestId('btn-save-maze').props.accessibilityState.disabled).toBe(true);
    });
  });

  describe('StatusBanner', () => {
    it('renders SCAN_COMPLETE status with 100% coverage and wall count', () => {
      const screen = render(
        <StatusBanner
          status={{
            severity: 'success',
            headline: 'Scan complete',
            description: 'Scan complete: 100% of reachable cells, 14 walls found.',
            nextAction: 'Ready for A→B navigation or next run.',
            requiresRecover: false,
            isEstopLatched: false,
          }}
          autonomy={{
            mode: 'SCAN',
            stage: 'SCAN_COMPLETE',
            faultReason: '',
            goal: null,
            scan: {
              coverage_pct: 100,
              frontier_count: 0,
              reachable_cells: 16,
              surveyed_cells: 16,
              known_edges: 32,
              wall_edges: 14,
            },
          }}
          robotCell={{ row: 2, col: 3, heading: 0, label: 'N', inside: true }}
          selectedCell={null}
          autonomyError=""
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Scan complete');
      expect(screen.getByTestId('status-banner-msg').props.children).toContain('14 walls found');
      expect(screen.getByTestId('autonomy-status').props.children.join('')).toContain('STAGE: SCAN_COMPLETE');
    });

    it('renders SCAN_INCOMPLETE status with reason', () => {
      const screen = render(
        <StatusBanner
          status={{
            severity: 'warning',
            headline: 'Scan incomplete',
            description: 'Scan stopped before all frontiers were explored.',
            nextAction: 'Check robot pose or press Recover.',
            requiresRecover: false,
            isEstopLatched: false,
          }}
          autonomy={{
            mode: 'SCAN',
            stage: 'SCAN_INCOMPLETE',
            faultReason: '',
            goal: null,
            scan: {
              coverage_pct: 60,
              frontier_count: 3,
              reachable_cells: 10,
              surveyed_cells: 6,
              known_edges: 15,
              wall_edges: 5,
              reason: 'Scan stopped before all frontiers were explored.',
            },
          }}
          robotCell={{ row: 2, col: 3, heading: 0, label: 'N', inside: true }}
          selectedCell={null}
          autonomyError=""
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Scan incomplete');
      expect(screen.getByTestId('status-banner-msg').props.children).toBe('Scan stopped before all frontiers were explored.');
    });

    it('renders SCAN_INCOMPLETE status with custom brain scan.reason ("Pose uncertain: cannot confirm edge without localization")', () => {
      const mockScan = {
        coverage_pct: 75,
        frontier_count: 2,
        reachable_cells: 14,
        surveyed_cells: 10,
        known_edges: 25,
        wall_edges: 11,
        unreachable_cells: null,
        unreachable_edges: null,
        reason: 'Pose uncertain: cannot confirm edge without localization',
      };
      const screen = render(
        <StatusBanner
          status={{
            severity: 'warning',
            headline: 'Scan incomplete',
            description: mockScan.reason,
            nextAction: 'Check robot pose or press Recover.',
            requiresRecover: false,
            isEstopLatched: false,
          }}
          autonomy={{
            mode: 'SCAN',
            stage: 'SCAN_INCOMPLETE',
            faultReason: '',
            goal: null,
            scan: mockScan,
          }}
          robotCell={{ row: 1, col: 2, heading: 2, label: 'S', inside: true }}
          selectedCell={null}
          autonomyError=""
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Scan incomplete');
      expect(screen.getByTestId('status-banner-msg').props.children).toBe(
        'Pose uncertain: cannot confirm edge without localization',
      );
    });

    it('renders severity, headline, next step and recover button when needed', () => {
      const screen = render(
        <StatusBanner
          status={{
            severity: 'danger',
            headline: 'Emergency Stop Active',
            description: 'Emergency stop is on. Press Recover to continue.',
            nextAction: 'Press Recover to clear the safety latch, reposition, and re-arm.',
            requiresRecover: true,
            isEstopLatched: true,
          }}
          autonomy={{
            mode: 'MANUAL',
            stage: 'FAULT',
            faultReason: 'E-STOP latched',
            goal: null,
          }}
          robotCell={{ row: 1, col: 2, heading: 0, label: 'N', inside: true }}
          selectedCell={{ row: 4, col: 5 }}
          autonomyError="Custom error"
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Emergency Stop Active');
      expect(screen.getByTestId('status-banner-msg').props.children).toBe('Emergency stop is on. Press Recover to continue.');
      expect(screen.queryByTestId('btn-recover')).toBeNull();    // owner decision 2026-12-09: no Recover button

      expect(screen.getByTestId('autonomy-error').props.children).toBe('Custom error');
    });

    it('shows details with autonomy stage, robot cell, and selected target cell', () => {
      const screen = render(
        <StatusBanner
          status={{
            severity: 'success',
            headline: 'Escaped!',
            description: 'The robot escaped!',
            nextAction: 'Mission complete.',
            requiresRecover: false,
            isEstopLatched: false,
          }}
          autonomy={{
            mode: 'ESCAPE',
            stage: 'ESCAPED',
            faultReason: '',
            goal: null,
          }}
          robotCell={{ row: 0, col: 7, heading: 1, label: 'E', inside: true }}
          selectedCell={null}
          autonomyError=""
        />,
      );

      expect(screen.getByTestId('autonomy-status').props.children.join('')).toContain('MODE: ESCAPE · STAGE: ESCAPED');
      expect(screen.getByTestId('robot-cell').props.children.join('')).toContain('A: (0,7) E');
    });
  });

  describe('Dpad', () => {
    it('renders directional buttons, handles drive hold and stop, and changes speeds', () => {
      const onDrive = jest.fn();
      const onSpeed = jest.fn();

      const screen = render(
        <Dpad
          onDrive={onDrive}
          speed={0.5}
          onSpeedChange={onSpeed}
          keysActive={false}
        />,
      );

      expect(screen.getByTestId('dpad-container')).toBeTruthy();

      // Press speed selector
      fireEvent.press(screen.getByTestId('speed-1'));
      expect(onSpeed).toHaveBeenCalledWith(1.0);

      // Press Up, Down, Left, Right
      fireEvent(screen.getByTestId('dpad-up'), 'pressIn');
      expect(onDrive).toHaveBeenCalledWith(0.5, 0);

      fireEvent(screen.getByTestId('dpad-up'), 'pressOut');
      expect(onDrive).toHaveBeenCalledWith(0, 0);

      fireEvent.press(screen.getByTestId('dpad-stop'));
      expect(onDrive).toHaveBeenCalledWith(0, 0);
    });
  });

  describe('MapLegend', () => {
    it('renders all legend items matching the web MapLegend', () => {
      const screen = render(<MapLegend />);
      expect(screen.getByTestId('map-legend')).toBeTruthy();
      expect(screen.getByText(/Robot Cell/)).toBeTruthy();
      expect(screen.getByText(/Destination/)).toBeTruthy();
      expect(screen.getByText(/Visited Path/)).toBeTruthy();
      expect(screen.getByText(/Walls \/ Obstacles/)).toBeTruthy();
      expect(screen.getByText(/Sonar Cones/)).toBeTruthy();
    });
  });

  describe('AdvancedDrawer', () => {
    it('expands, selects algorithm, shows diagnostics and controls lease', () => {
      const setAlgo = jest.fn();
      const onToggle = jest.fn();
      const onSolve = jest.fn();
      const onAcquire = jest.fn();
      const onRelease = jest.fn();

      const screen = render(
        <AdvancedDrawer
          mazeActive={false}
          mazeAlgo="FLOOD_FILL"
          setMazeAlgo={setAlgo}
          mazeStage="IDLE"
          onMazeToggle={onToggle}
          onMazeSolve={onSolve}
          leaseRemainingMs={1200}
          onAcquireLease={onAcquire}
          onReleaseLease={onRelease}
          telemetry={{
            ms: 100,
            ack: 1,
            state: 'ARMED',
            ticksL: 120,
            ticksR: 122,
            rangeMm: 400,
            valid: true,
            fault: 0,
            pwmL: 150,
            pwmR: 150,
            batteryMv: 7800,
            batteryPct: 75,
            x: 0,
            y: 0,
            theta: 0,
          }}
          isWheelSlip={false}
        />,
      );

      // Expand drawer
      fireEvent.press(screen.getByTestId('advanced-toggle'));

      // Check lease status
      expect(screen.getByTestId('teleop-lease-status').props.children).toContain('LEASE HELD');

      // Select algorithm
      fireEvent.press(screen.getByTestId('algo-WALL_LEFT'));
      expect(setAlgo).toHaveBeenCalledWith('WALL_LEFT');

      // Maze toggle & solve
      fireEvent.press(screen.getByTestId('btn-maze-toggle'));
      expect(onToggle).toHaveBeenCalled();

      fireEvent.press(screen.getByTestId('btn-maze-solve'));
      expect(onSolve).toHaveBeenCalled();

      // Telemetry diagnostics
      expect(screen.getByText('120 / 122')).toBeTruthy();
      expect(screen.getByTestId('pwm-applied')).toBeTruthy();
      expect(screen.getByTestId('pwm-applied').props.children.join('')).toContain('150 / 150');
      expect(screen.getByText('0x00')).toBeTruthy();
      expect(screen.getByText('OK')).toBeTruthy();
    });

    it('shows honest applied PWM and FORWARD BLOCKED in HUD when manualBlocked is active', () => {
      const screen = render(
        <AdvancedDrawer
          mazeActive={false}
          mazeAlgo="FLOOD_FILL"
          setMazeAlgo={jest.fn()}
          mazeStage="IDLE"
          onMazeToggle={jest.fn()}
          onMazeSolve={jest.fn()}
          leaseRemainingMs={0}
          onAcquireLease={jest.fn()}
          onReleaseLease={jest.fn()}
          telemetry={{
            ms: 100,
            ack: 1,
            state: 'ARMED',
            ticksL: 120,
            ticksR: 122,
            rangeMm: 120,
            valid: true,
            fault: 0,
            pwmL: 0,
            pwmR: 0,
            pwmSource: 'firmware_applied',
            manualBlocked: 'obstacle',
            batteryMv: 7800,
            batteryPct: 75,
            x: 0,
            y: 0,
            theta: 0,
          }}
          isWheelSlip={false}
        />,
      );

      // Expand drawer
      fireEvent.press(screen.getByTestId('advanced-toggle'));

      // Check honest PWM tile and label
      expect(screen.getByText('PWM APPLIED (L / R)')).toBeTruthy();
      const blockedPwm = screen.getByTestId('pwm-applied-blocked');
      expect(blockedPwm).toBeTruthy();
      expect(blockedPwm.props.children.join('')).toContain('0 / 0');
      expect(blockedPwm.props.children.join('')).toContain(' — FORWARD BLOCKED');
    });

    it('shows (req) marker on PWM APPLIED label when pwmSource is requested fallback', () => {
      const screen = render(
        <AdvancedDrawer
          mazeActive={false}
          mazeAlgo="FLOOD_FILL"
          setMazeAlgo={jest.fn()}
          mazeStage="IDLE"
          onMazeToggle={jest.fn()}
          onMazeSolve={jest.fn()}
          leaseRemainingMs={0}
          onAcquireLease={jest.fn()}
          onReleaseLease={jest.fn()}
          telemetry={{
            ms: 100,
            ack: 1,
            state: 'ARMED',
            ticksL: 120,
            ticksR: 122,
            rangeMm: 400,
            valid: true,
            fault: 0,
            pwmL: 100,
            pwmR: 100,
            pwmSource: 'requested',
            manualBlocked: '',
            batteryMv: 7800,
            batteryPct: 75,
            x: 0,
            y: 0,
            theta: 0,
          }}
          isWheelSlip={false}
        />,
      );

      fireEvent.press(screen.getByTestId('advanced-toggle'));
      expect(screen.getByText('PWM APPLIED (L / R) (req)')).toBeTruthy();
      expect(screen.getByTestId('pwm-applied')).toBeTruthy();
      expect(screen.queryByTestId('pwm-applied-blocked')).toBeNull();
    });
  });

  describe('MazeMap (non-square, dynamic 3..16 dimensions)', () => {
    it('renders 4x4 maze and handles cell selection', () => {
      const onSelect = jest.fn();
      const screen = render(
        <MazeMap
          mapData={{ width: 80, height: 80, data: [], occupied_cells: [{ x: 1, y: 1 }] }}
          mazeDims={{ rows: 4, cols: 4, cell: 0.35 }}
          robotPose={{ row: 0, col: 0, heading: 0, label: 'N', inside: true }}
          selectedCell={{ row: 2, col: 3 }}
          onSelectCell={onSelect}
          visitedCells={new Set(['0,0', '0,1'])}
        />,
      );

      expect(screen.getByTestId('maze-map')).toBeTruthy();
      expect(screen.getByTestId('maze-map-count').props.children.join('')).toContain('MAP OCCUPIED: 1');

      const cells = screen.getAllByTestId('maze-map-cell');
      expect(cells.length).toBe(16);

      fireEvent.press(screen.getByLabelText('Cell 1,2'));
      expect(onSelect).toHaveBeenCalledWith({ row: 1, col: 2 });
    });

    it('renders 5x7 non-square maze correctly', () => {
      const screen = render(
        <MazeMap
          mapData={{ width: 80, height: 80, data: [], occupied_cells: [] }}
          mazeDims={{ rows: 5, cols: 7, cell: 0.35 }}
          robotPose={{ row: 2, col: 3, heading: 1, label: 'E', inside: true }}
          selectedCell={null}
          onSelectCell={jest.fn()}
        />,
      );

      const cells = screen.getAllByTestId('maze-map-cell');
      expect(cells.length).toBe(35);
    });

    it('renders 16x16 maximum size maze without crashing', () => {
      const screen = render(
        <MazeMap
          mapData={null}
          mazeDims={{ rows: 16, cols: 16, cell: 0.35 }}
          robotPose={{ row: 15, col: 15, heading: 2, label: 'S', inside: true }}
          selectedCell={{ row: 0, col: 0 }}
          onSelectCell={jest.fn()}
        />,
      );

      const cells = screen.getAllByTestId('maze-map-cell');
      expect(cells.length).toBe(256);
    });

    it('matches web Cartesian row-to-screen-y convention: obstacle at (row 4, col 3) is on screen top row, obstacle at (row 0, col 6) is on screen bottom row', () => {
      const onSelect = jest.fn();
      const screen = render(
        <MazeMap
          mapData={{
            width: 7,
            height: 5,
            data: [],
            occupied_cells: [
              { x: 3, y: 4 }, // Top row (r=4), col 3
              { x: 6, y: 0 }, // Bottom row (r=0), col 6
            ],
          }}
          mazeDims={{ rows: 5, cols: 7, cell: 0.35 }}
          robotPose={{ row: 2, col: 3, heading: 1, label: 'E', inside: true }}
          selectedCell={null}
          onSelectCell={onSelect}
        />,
      );

      const cells = screen.getAllByTestId('maze-map-cell');
      expect(cells.length).toBe(35); // 5 rows * 7 cols

      // On screen, row 4 is the top row (first 7 cells: indices 0..6)
      // Cell (row 4, col 3) is at index 0 * 7 + 3 = 3
      const topObstacleCell = cells[3];
      expect(topObstacleCell.props.accessibilityLabel).toBe('Cell 4,3');

      // On screen, row 0 is the bottom row (last 7 cells: indices 28..34)
      // Cell (row 0, col 6) is at index 4 * 7 + 6 = 34
      const bottomObstacleCell = cells[34];
      expect(bottomObstacleCell.props.accessibilityLabel).toBe('Cell 0,6');

      // Tapping screen top-left cell (index 0, which is row 4, col 0) sends { row: 4, col: 0 }
      // matching exactly web handleCanvasClick convention for top-left
      fireEvent.press(cells[0]);
      expect(onSelect).toHaveBeenCalledWith({ row: 4, col: 0 });

      // Tapping screen bottom-left cell (index 28, which is row 0, col 0) sends { row: 0, col: 0 }
      // matching web handleCanvasClick convention for bottom-left
      fireEvent.press(cells[28]);
      expect(onSelect).toHaveBeenCalledWith({ row: 0, col: 0 });
    });

    it('renders destination cell B from goalCell fallback matching web convention', () => {
      const screen = render(
        <MazeMap
          mapData={{ width: 7, height: 5, data: [], occupied_cells: [] }}
          mazeDims={{ rows: 5, cols: 7, cell: 0.35 }}
          robotPose={{ row: 2, col: 3, heading: 1, label: 'E', inside: true }}
          selectedCell={null}
          goalCell={{ row: 4, col: 6 }} // Top-right in 5x7
          onSelectCell={jest.fn()}
        />,
      );

      // Destination B is at (row 4, col 6) which is at screen top-right (index 6)
      const cells = screen.getAllByTestId('maze-map-cell');
      const topRightCell = cells[6];
      expect(topRightCell.props.accessibilityLabel).toBe('Cell 4,6');
      expect(within(topRightCell).getByText('B')).toBeTruthy();
    });

    it('matches web heading arrow directions for N (▲), E (▶), S (▼), W (◀)', () => {
      const headings = [
        { h: 0, arrow: '▲', label: 'North' },
        { h: 1, arrow: '▶', label: 'East' },
        { h: 2, arrow: '▼', label: 'South' },
        { h: 3, arrow: '◀', label: 'West' },
      ];

      for (const { h, arrow } of headings) {
        const screen = render(
          <MazeMap
            mapData={null}
            mazeDims={{ rows: 5, cols: 7, cell: 0.35 }}
            robotPose={{ row: 2, col: 3, heading: h, label: 'E', inside: true }}
            selectedCell={null}
            onSelectCell={jest.fn()}
          />,
        );
        expect(screen.getByText(arrow)).toBeTruthy();
      }
    });
  });

  describe('Contract and Parity Guardrails', () => {
    it('fails if App.tsx or any component calls global fetch directly', () => {
      const fs = require('fs');
      const path = require('path');
      const root = path.resolve(__dirname || process.cwd());
      const appFile = path.resolve(process.cwd(), 'App.tsx');
      const componentsDir = path.resolve(process.cwd(), 'src/components');

      const appCode = fs.readFileSync(appFile, 'utf8');
      const appDirectFetches = [...appCode.matchAll(/(?<![\w.])fetch\s*\(/g)];
      expect(appDirectFetches).toHaveLength(0);

      const componentFiles = fs.readdirSync(componentsDir).filter((f: string) => f.endsWith('.tsx'));
      for (const comp of componentFiles) {
        const compCode = fs.readFileSync(path.join(componentsDir, comp), 'utf8');
        const compDirectFetches = [...compCode.matchAll(/(?<![\w.])fetch\s*\(/g)];
        expect(compDirectFetches).toHaveLength(0);
      }
    });

    it('verifies all required website parity testIDs exist across components', () => {
      // 1. battery-voltage (App.tsx)
      // 2. maze-setup + place-grid (GuidedStepper.tsx); no btn-arm since 2026-12-09
      // 3. connection-status-pill (App.tsx)
      // 4. heatmap-legend (MapLegend.tsx)
      // 7. robot-state-pill (App.tsx)
      // 8. teleop-lease-card (AdvancedDrawer.tsx)
      // 9. toggle-heatmap (AdvancedDrawer.tsx)

      const screenStepper = render(
        <GuidedStepper
          hasPlacedRobot={false}
          stage="IDLE"
          rows={4}
          cols={4}
          mazeConfig={{ rows: 4, cols: 4, inner_mm: 350, wall_mm: 15 }}
          onSaveMaze={jest.fn()}
          isSavingMaze={false}
          mazeMsg=""
          placeRow={0}
          placeCol={0}
          placeHeading={0}
          placePicked={false}
          onPick={jest.fn()}
          onPlaceRobot={jest.fn()}
          placeMsg=""
          isPlacing={false}
        />,
      );
      expect(screenStepper.getByTestId('place-grid')).toBeTruthy();
      expect(screenStepper.getByTestId('maze-setup')).toBeTruthy();
      expect(screenStepper.queryByTestId('btn-arm')).toBeNull();

      const screenLegend = render(<MapLegend showHeatmap={true} />);
      expect(screenLegend.getByTestId('heatmap-legend')).toBeTruthy();

      const screenDrawer = render(
        <AdvancedDrawer
          mazeActive={false}
          mazeAlgo="FLOOD_FILL"
          setMazeAlgo={jest.fn()}
          mazeStage="IDLE"
          onMazeToggle={jest.fn()}
          onMazeSolve={jest.fn()}
          leaseRemainingMs={0}
          onAcquireLease={jest.fn()}
          onReleaseLease={jest.fn()}
          telemetry={{
            ms: 0, ack: 0, state: 'DISARMED', ticksL: 0, ticksR: 0, rangeMm: 400,
            valid: true, fault: 0, pwmL: 0, pwmR: 0, batteryMv: 7800, batteryPct: 75,
            x: 0, y: 0, theta: 0,
          }}
          showHeatmap={false}
          onToggleHeatmap={jest.fn()}
        />,
      );
      // Expand drawer
      fireEvent.press(screenDrawer.getByTestId('advanced-toggle'));
      expect(screenDrawer.getByTestId('teleop-lease-card')).toBeTruthy();
      expect(screenDrawer.getByTestId('toggle-heatmap')).toBeTruthy();
    });
  });
});
