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
import { RecoverModal } from '../../src/components/RecoverModal';
import { MazeMap } from '../../src/components/MazeMap';
import { theme } from '../../src/theme';

describe('MOBILE-UI Component Suite', () => {
  describe('ModeCards', () => {
    it('renders all four mode cards including Scan the maze', () => {
      const onEscape = jest.fn();
      const onManual = jest.fn();
      const onAuto = jest.fn();
      const onScanStart = jest.fn();
      const onScanStop = jest.fn();

      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          isArmed={true}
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
          isArmed={true}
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
          isArmed={true}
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
          isArmed={true}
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
          isArmed={true}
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
          isArmed={false}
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
          isArmed={true}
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
          isArmed={true}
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

    it('disables Autonomous button when no cell is selected', () => {
      const onAuto = jest.fn();
      const screen = render(
        <ModeCards
          currentMode="MANUAL"
          isArmed={true}
          selectedCell={null}
          onEscape={jest.fn()}
          onManual={jest.fn()}
          onAutonomousGo={onAuto}
        />,
      );

      const btn = screen.getByLabelText('AUTONOMOUS');
      expect(btn.props.accessibilityState.disabled).toBe(true);
      fireEvent.press(btn);
      expect(onAuto).not.toHaveBeenCalled();
    });
  });

  describe('GuidedStepper', () => {
    it('renders all 3 steps and place robot form when disarmed', () => {
      const setRow = jest.fn();
      const setCol = jest.fn();
      const setHeading = jest.fn();
      const onPlace = jest.fn();
      const onArm = jest.fn();

      const screen = render(
        <GuidedStepper
          hasPlacedRobot={false}
          isArmed={false}
          currentMode="MANUAL"
          placeRow="1"
          setPlaceRow={setRow}
          placeCol="2"
          setPlaceCol={setCol}
          placeHeading={0}
          setPlaceHeading={setHeading}
          onPlaceRobot={onPlace}
          placeMsg="Placed OK"
          isPlacing={false}
          onArmToggle={onArm}
        />,
      );

      expect(screen.getByTestId('step-place-robot')).toBeTruthy();
      expect(screen.getByTestId('step-arm-motors')).toBeTruthy();
      expect(screen.getByTestId('step-choose-mode')).toBeTruthy();
      expect(screen.getByTestId('place-robot')).toBeTruthy();

      fireEvent.changeText(screen.getByLabelText('Place row'), '3');
      expect(setRow).toHaveBeenCalledWith('3');

      fireEvent.press(screen.getByLabelText('Facing S'));
      expect(setHeading).toHaveBeenCalledWith(2);

      fireEvent.press(screen.getByLabelText('PLACE ROBOT'));
      expect(onPlace).toHaveBeenCalled();

      expect(screen.getByTestId('place-robot-msg').props.children).toBe('Placed OK');
    });

    it('hides place robot interactive panel when ARMED', () => {
      const screen = render(
        <GuidedStepper
          hasPlacedRobot={true}
          isArmed={true}
          currentMode="MANUAL"
          placeRow="0"
          setPlaceRow={jest.fn()}
          placeCol="0"
          setPlaceCol={jest.fn()}
          placeHeading={0}
          setPlaceHeading={jest.fn()}
          onPlaceRobot={jest.fn()}
          placeMsg=""
          isPlacing={false}
          onArmToggle={jest.fn()}
        />,
      );

      expect(screen.queryByTestId('place-robot')).toBeNull();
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
          onRecoverClick={jest.fn()}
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
          onRecoverClick={jest.fn()}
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
          onRecoverClick={jest.fn()}
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Scan incomplete');
      expect(screen.getByTestId('status-banner-msg').props.children).toBe(
        'Pose uncertain: cannot confirm edge without localization',
      );
    });

    it('renders severity, headline, next step and recover button when needed', () => {
      const onRecover = jest.fn();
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
          onRecoverClick={onRecover}
        />,
      );

      expect(screen.getByTestId('status-banner-title').props.children).toBe('Emergency Stop Active');
      expect(screen.getByTestId('status-banner-msg').props.children).toBe('Emergency stop is on. Press Recover to continue.');
      expect(screen.getByTestId('btn-recover')).toBeTruthy();
      fireEvent.press(screen.getByTestId('btn-recover'));
      expect(onRecover).toHaveBeenCalled();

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
          onRecoverClick={jest.fn()}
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

  describe('RecoverModal', () => {
    it('executes 3-step recovery flow with prefilled position, sim pose and retry', async () => {
      const originalFetch = globalThis.fetch;
      const calls: string[] = [];

      (globalThis.fetch as jest.Mock) = jest.fn().mockImplementation(async (url: string, options?: any) => {
        const u = String(url);
        calls.push(u);

        if (u.endsWith('/api/disarm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/status')) {
          return { ok: true, status: 200, json: async () => ({ robot_state: 'DISARMED', state: 'DISARMED' }) };
        }
        if (u.endsWith('/api/sim/pose')) {
          return {
            ok: true,
            status: 200,
            json: async () => ({ available: true, row: 2, col: 3, heading: 1, heading_label: 'East' }),
          };
        }
        if (u.endsWith('/api/brain/realign')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/arm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        return { ok: true, status: 200, json: async () => ({}) };
      });

      const onRecoverSuccess = jest.fn();
      const screen = render(
        <RecoverModal
          isOpen={true}
          onClose={jest.fn()}
          gatewayBase="http://echomaze.local:8080"
          currentCell={{ row: 1, col: 1, heading: 0 }}
          maxRows={8}
          maxCols={8}
          onRecoverSuccess={onRecoverSuccess}
          onError={jest.fn()}
        />,
      );

      // Wait for Disarm step to complete and transition to ASK_POSITION
      await waitFor(() => expect(screen.getByTestId('recover-use-sim-pos')).toBeTruthy());

      // Use simulator position
      fireEvent.press(screen.getByTestId('recover-use-sim-pos'));
      expect(screen.getByTestId('recover-row').props.value).toBe('2');
      expect(screen.getByTestId('recover-col').props.value).toBe('3');

      // Check mismatch warning triggered when differing from currentCell (1,1)
      fireEvent.press(screen.getByTestId('recover-confirm-btn'));
      await waitFor(() => expect(screen.getByTestId('recover-mismatch-warning')).toBeTruthy());

      // Confirm mismatch
      fireEvent.press(screen.getByTestId('recover-confirm-btn'));

      globalThis.fetch = originalFetch;
    });
    it('drives the Recover modal through recoverFlow with mocked ARM failure -> retry -> success', async () => {
      const originalFetch = globalThis.fetch;
      let armAttempts = 0;
      let disarmPolls = 0;
      let armedPolls = 0;

      (globalThis.fetch as jest.Mock) = jest.fn().mockImplementation(async (url: string, options?: any) => {
        const u = String(url);

        if (u.endsWith('/api/disarm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/status')) {
          // If we have not successfully armed yet, return DISARMED
          if (armAttempts < 2) {
            disarmPolls++;
            return { ok: true, status: 200, json: async () => ({ state: 'DISARMED', robot_state: 'DISARMED' }) };
          }
          // After attempt 2 succeeded, return ARMED
          armedPolls++;
          return { ok: true, status: 200, json: async () => ({ state: 'ARMED', robot_state: 'ARMED' }) };
        }
        if (u.endsWith('/api/sim/pose')) {
          return { ok: true, status: 200, json: async () => ({ available: false }) };
        }
        if (u.endsWith('/api/brain/realign')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/arm')) {
          armAttempts++;
          if (armAttempts === 1) {
            // Attempt 1 fails: interlock active
            return { ok: false, status: 409, json: async () => ({ detail: 'Arm rejected: interlock active' }) };
          }
          // Attempt 2 succeeds
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        return { ok: true, status: 200, json: async () => ({}) };
      });

      const onRecoverSuccess = jest.fn();
      const onError = jest.fn();

      const screen = render(
        <RecoverModal
          isOpen={true}
          onClose={jest.fn()}
          gatewayBase="http://echomaze.local:8080"
          currentCell={{ row: 0, col: 0, heading: 0 }}
          maxRows={8}
          maxCols={8}
          onRecoverSuccess={onRecoverSuccess}
          onError={onError}
        />,
      );

      // Verify recover-panel testID is present
      expect(screen.getByTestId('recover-panel')).toBeTruthy();

      // Wait for Disarm step to complete and transition to ASK_POSITION
      await waitFor(() => expect(screen.getByTestId('recover-confirm-btn')).toBeTruthy());

      // Confirm placement coordinates (0, 0 matches currentCell so no mismatch popup)
      fireEvent.press(screen.getByTestId('recover-confirm-btn'));

      // Verify attempt 1 failure triggered retry notice in status message
      await waitFor(() => {
        const msg = screen.queryByTestId('recover-status-msg');
        expect(msg?.props?.children).toContain('Arm not accepted yet (attempt 1/5');
      });

      // Verify bounded retry proceeded to attempt 2 and succeeded
      await waitFor(() => {
        expect(armAttempts).toBe(2);
        expect(onRecoverSuccess).toHaveBeenCalled();
      });

      globalThis.fetch = originalFetch;
    });

    it('when poseKnown=false: opens empty with notice, keeps sim button, disables confirm until entry', async () => {
      const originalFetch = globalThis.fetch;
      (globalThis.fetch as jest.Mock) = jest.fn().mockImplementation(async (url: string) => {
        const u = String(url);
        if (u.endsWith('/api/disarm')) {
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/status')) {
          return { ok: true, status: 200, json: async () => ({ robot_state: 'DISARMED', state: 'DISARMED' }) };
        }
        if (u.endsWith('/api/sim/pose')) {
          return {
            ok: true,
            status: 200,
            json: async () => ({ available: true, row: 2, col: 1, heading: 0, heading_label: 'North' }),
          };
        }
        return { ok: true, status: 200, json: async () => ({}) };
      });

      const onRecoverSuccess = jest.fn();
      const screen = render(
        <RecoverModal
          isOpen={true}
          onClose={jest.fn()}
          gatewayBase="http://echomaze.local:8080"
          currentCell={{ row: 0, col: 0, heading: 0 }}
          maxRows={8}
          maxCols={8}
          poseKnown={false}
          onRecoverSuccess={onRecoverSuccess}
          onError={jest.fn()}
        />,
      );

      // Wait for Disarm step to complete and transition to ASK_POSITION
      await waitFor(() => expect(screen.getByTestId('recover-confirm-btn')).toBeTruthy());

      // 1. Notice is displayed
      const notice = screen.getByTestId('recover-pose-unknown');
      expect(notice).toBeTruthy();
      expect(notice.props.children).toBe(
        'Position unknown after manual driving: enter where the car really is',
      );

      // 2. Row and Col inputs open empty (testID recover-row-empty / recover-col-empty)
      const rowEmpty = screen.getByTestId('recover-row-empty');
      const colEmpty = screen.getByTestId('recover-col-empty');
      expect(rowEmpty.props.value).toBe('');
      expect(colEmpty.props.value).toBe('');

      // 3. Confirm button is disabled
      const confirmBtn = screen.getByTestId('recover-confirm-btn');
      expect(confirmBtn.props.disabled || confirmBtn.props.accessibilityState?.disabled).toBe(true);

      // 4. Typing into empty inputs sets entered=true and enables confirm
      fireEvent.changeText(rowEmpty, '3');
      fireEvent.changeText(colEmpty, '4');
      await waitFor(() => {
        expect(screen.getByTestId('recover-row').props.value).toBe('3');
        expect(screen.getByTestId('recover-col').props.value).toBe('4');
        expect(screen.getByTestId('recover-confirm-btn').props.accessibilityState?.disabled).toBe(false);
      });

      globalThis.fetch = originalFetch;
    });

    it('when poseKnown=false: Use simulator position populates fields and confirms in 1 click without mismatch warning', async () => {
      const originalFetch = globalThis.fetch;
      const realigns: any[] = [];
      let isArmed = false;

      (globalThis.fetch as jest.Mock) = jest.fn().mockImplementation(async (url: string, init?: any) => {
        const u = String(url);
        if (u.endsWith('/api/disarm')) {
          isArmed = false;
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/status')) {
          const s = isArmed ? 'ARMED' : 'DISARMED';
          return { ok: true, status: 200, json: async () => ({ robot_state: s, state: s }) };
        }
        if (u.endsWith('/api/sim/pose')) {
          return {
            ok: true,
            status: 200,
            json: async () => ({ available: true, row: 2, col: 1, heading: 0, heading_label: 'North' }),
          };
        }
        if (u.endsWith('/api/brain/realign')) {
          realigns.push(JSON.parse(init.body));
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        if (u.endsWith('/api/arm')) {
          isArmed = true;
          return { ok: true, status: 200, json: async () => ({ status: 'OK' }) };
        }
        return { ok: true, status: 200, json: async () => ({}) };
      });

      const onRecoverSuccess = jest.fn();
      const screen = render(
        <RecoverModal
          isOpen={true}
          onClose={jest.fn()}
          gatewayBase="http://echomaze.local:8080"
          currentCell={{ row: 0, col: 0, heading: 0 }}
          maxRows={8}
          maxCols={8}
          poseKnown={false}
          onRecoverSuccess={onRecoverSuccess}
          onError={jest.fn()}
        />,
      );

      // Wait for Disarm step to complete and transition to ASK_POSITION
      await waitFor(() => expect(screen.getByTestId('recover-use-sim-pos')).toBeTruthy());

      // Use simulator position
      fireEvent.press(screen.getByTestId('recover-use-sim-pos'));
      expect(screen.getByTestId('recover-row').props.value).toBe('2');
      expect(screen.getByTestId('recover-col').props.value).toBe('1');

      // Confirm button is now enabled
      const confirmBtn = screen.getByTestId('recover-confirm-btn');
      expect(confirmBtn.props.accessibilityState?.disabled).toBe(false);

      // Click confirm: places immediately in 1 click (no mismatch popup even though (2,1) != (0,0))
      fireEvent.press(confirmBtn);

      await waitFor(() => {
        expect(screen.queryByTestId('recover-mismatch-warning')).toBeNull();
        expect(realigns.length).toBe(1);
        expect(realigns[0]).toEqual({ start_row: 2, start_col: 1, start_heading: 0 });
        expect(onRecoverSuccess).toHaveBeenCalled();
      });

      globalThis.fetch = originalFetch;
    });

    it('provides one-tap E-STOP directly inside RecoverModal while open and triggers onEstop', async () => {
      const onEstop = jest.fn();
      const screen = render(
        <RecoverModal
          isOpen={true}
          onClose={jest.fn()}
          gatewayBase="http://echomaze.local:8080"
          currentCell={{ row: 1, col: 1, heading: 0 }}
          maxRows={8}
          maxCols={8}
          onRecoverSuccess={jest.fn()}
          onError={jest.fn()}
          onEstop={onEstop}
        />,
      );

      const estopBtn = screen.getByTestId('btn-estop-modal');
      expect(estopBtn).toBeTruthy();
      fireEvent.press(estopBtn);
      expect(onEstop).toHaveBeenCalledTimes(1);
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
      // 2. btn-arm (GuidedStepper.tsx)
      // 3. connection-status-pill (App.tsx)
      // 4. heatmap-legend (MapLegend.tsx)
      // 5. place-heading (GuidedStepper.tsx)
      // 6. recover-panel (RecoverModal.tsx)
      // 7. robot-state-pill (App.tsx)
      // 8. teleop-lease-card (AdvancedDrawer.tsx)
      // 9. toggle-heatmap (AdvancedDrawer.tsx)

      const screenStepper = render(
        <GuidedStepper
          hasPlacedRobot={false}
          isArmed={false}
          currentMode="MANUAL"
          placeRow="0"
          setPlaceRow={jest.fn()}
          placeCol="0"
          setPlaceCol={jest.fn()}
          placeHeading={0}
          setPlaceHeading={jest.fn()}
          onPlaceRobot={jest.fn()}
          placeMsg=""
          isPlacing={false}
          onArmToggle={jest.fn()}
        />,
      );
      expect(screenStepper.getByTestId('place-heading')).toBeTruthy();
      expect(screenStepper.getByTestId('btn-arm')).toBeTruthy();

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
