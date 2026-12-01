import React, { useState } from 'react';
import {
  View,
  Text,
  TouchableOpacity,
  StyleSheet,
  LayoutChangeEvent,
  ViewStyle,
  DimensionValue,
} from 'react-native';
import { theme } from '../theme';
import { MapLegend } from './MapLegend';
import type { GridCell, MapData, MazeDimensions, RobotPose, TelemetryData } from '../logic/types';

export interface MazeMapProps {
  mapData: MapData | null;
  mazeDims: MazeDimensions;
  robotPose: RobotPose;
  selectedCell: GridCell | null;
  goalCell?: GridCell | null;
  onSelectCell: (cell: GridCell) => void;
  visitedCells?: Set<string>;
  telemetry?: TelemetryData;
  loading?: boolean;
  showHeatmap?: boolean;
}

export const MazeMap: React.FC<MazeMapProps> = ({
  mapData,
  mazeDims,
  robotPose,
  selectedCell,
  goalCell,
  onSelectCell,
  visitedCells = new Set(),
  telemetry,
  loading = false,
  showHeatmap = false,
}) => {
  const [containerWidth, setContainerWidth] = useState(320);

  const rows = Math.max(3, Math.min(16, mazeDims.rows || 8));
  const cols = Math.max(3, Math.min(16, mazeDims.cols || 8));

  // Compute cell size dynamically based on available width and column count
  const cellSize = Math.floor((containerWidth - 24) / cols);
  const gridWidth = cellSize * cols;
  const gridHeight = cellSize * rows;

  const onLayout = (e: LayoutChangeEvent) => {
    const w = e.nativeEvent.layout.width;
    if (w > 0) setContainerWidth(w);
  };

  // Occupied cells count from mapData - mirrors web status stats.occupied_cells
  let occupiedCount = 0;
  if (typeof mapData?.stats?.occupied_cells === 'number') {
    occupiedCount = mapData.stats.occupied_cells;
  } else if (mapData?.occupied_cells) {
    occupiedCount = mapData.occupied_cells.length;
  } else if (mapData?.data) {
    occupiedCount = mapData.data.filter((v) => v > 50).length;
  }

  // Heading arrow: 0=N (▲), 1=E (▶), 2=S (▼), 3=W (◀)
  const headingArrows = ['▲', '▶', '▼', '◀'];
  const headingArrow = headingArrows[((robotPose.heading % 4) + 4) % 4] || '▲';

  // Sonar indicators from telemetry (supports camelCase and snake_case)
  const t = telemetry as any;
  const hasFrontSonar = ((t?.range_mm ?? t?.rangeMm) ?? 0) > 0;
  const hasLeftSonar = ((t?.left_range_mm ?? t?.leftRangeMm) ?? 0) > 0;
  const hasRightSonar = ((t?.right_range_mm ?? t?.rightRangeMm) ?? 0) > 0;

  const getSonarStyle = (dir: 'front' | 'left' | 'right', heading: number): ViewStyle => {
    let effectiveDir = heading;
    if (dir === 'left') effectiveDir = (heading + 3) % 4;
    else if (dir === 'right') effectiveDir = (heading + 1) % 4;

    switch (effectiveDir) {
      case 0: // North
        return { top: 0, left: '20%' as DimensionValue, width: '60%' as DimensionValue, height: 3 };
      case 1: // East
        return { right: 0, top: '20%' as DimensionValue, width: 3, height: '60%' as DimensionValue };
      case 2: // South
        return { bottom: 0, left: '20%' as DimensionValue, width: '60%' as DimensionValue, height: 3 };
      case 3: // West
      default:
        return { left: 0, top: '20%' as DimensionValue, width: 3, height: '60%' as DimensionValue };
    }
  };

  // Target cell resolution: selectedCell takes priority, falls back to autonomy goalCell
  const targetCell = selectedCell ?? goalCell;

  // Render grid rows: EchoMaze robotics coordinate convention (Cartesian / web parity):
  // Row 0 is South (bottom of the maze).
  // Row (rows - 1) is North (top of the maze).
  // Col 0 is West (left of the maze).
  // Col (cols - 1) is East (right of the maze).
  // On-screen vertical rows are rendered from top (North, rows - 1) down to bottom (South, 0).
  const gridRows = [];
  for (let r = rows - 1; r >= 0; r--) {
    const rowCells = [];
    for (let c = 0; c < cols; c++) {
      const isRobot =
        robotPose.inside !== false &&
        robotPose.row === r &&
        robotPose.col === c;
      const isTarget = targetCell?.row === r && targetCell?.col === c;
      const isVisited = visitedCells.has(`${r},${c}`);

      // Check if this grid cell has obstacles from occupancy data
      let hasObstacle = false;
      if (mapData?.occupied_cells) {
        hasObstacle = mapData.occupied_cells.some(
          (pt) => Math.floor(pt.y) === r && Math.floor(pt.x) === c,
        );
      }
      if (!hasObstacle && mapData?.data && mapData.width && mapData.height) {
        const idx = r * mapData.width + c;
        if (idx >= 0 && idx < mapData.data.length && mapData.data[idx] > 50) {
          hasObstacle = true;
        }
      }

      rowCells.push(
        <TouchableOpacity
          key={`cell-${r}-${c}`}
          testID="maze-map-cell"
          accessibilityLabel={`Cell ${r},${c}`}
          activeOpacity={0.7}
          onPress={() => onSelectCell({ row: r, col: c })}
          style={[
            styles.cell,
            { width: cellSize, height: cellSize },
            isVisited && styles.cellVisited,
            hasObstacle && !isRobot && !isTarget && styles.cellObstacle,
            isRobot && styles.cellRobot,
            isTarget && styles.cellTarget,
          ]}
        >
          {isRobot && (
            <View style={styles.robotIndicator}>
              <Text style={styles.robotLabel}>A</Text>
              <Text
                style={[
                  styles.robotArrow,
                  { fontSize: Math.max(12, Math.floor(cellSize * 0.38)) },
                ]}
              >
                {headingArrow}
              </Text>
              {hasFrontSonar && (
                <View
                  style={[
                    styles.sonarCone,
                    getSonarStyle('front', robotPose.heading),
                  ]}
                />
              )}
              {hasLeftSonar && (
                <View
                  style={[
                    styles.sonarCone,
                    getSonarStyle('left', robotPose.heading),
                  ]}
                />
              )}
              {hasRightSonar && (
                <View
                  style={[
                    styles.sonarCone,
                    getSonarStyle('right', robotPose.heading),
                  ]}
                />
              )}
            </View>
          )}

          {isTarget && !isRobot && (
            <View style={styles.targetIndicator}>
              <View style={styles.targetRing} />
              <View style={styles.targetCenterDot} />
              <Text
                style={[
                  styles.targetLabel,
                  { fontSize: Math.max(9, Math.floor(cellSize * 0.28)) },
                ]}
              >
                B
              </Text>
            </View>
          )}

          {hasObstacle && !isRobot && !isTarget && (
            <View testID="maze-obstacle" style={styles.obstacleFill} />
          )}
        </TouchableOpacity>,
      );
    }
    gridRows.push(
      <View key={`row-${r}`} style={styles.gridRow}>
        {rowCells}
      </View>,
    );
  }

  return (
    <View style={styles.container} onLayout={onLayout}>
      <View style={styles.header}>
        <View style={styles.headerLeft}>
          <Text style={styles.title}>2D OCCUPANCY GRID & NAV</Text>
          <Text testID="maze-map-count" style={styles.countText}>
            MAP OCCUPIED: {occupiedCount}
          </Text>
          {loading && (
            <Text testID="maze-loading" style={styles.loadingText}>
              size unknown
            </Text>
          )}
        </View>
        <Text style={styles.subtitle}>Tap cell to target</Text>
      </View>

      <View
        testID="maze-map"
        style={[
          styles.gridContainer,
          { width: gridWidth, height: gridHeight },
        ]}
      >
        {gridRows}
      </View>

      <MapLegend showHeatmap={showHeatmap} />
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.border,
    borderRadius: theme.radius.md,
    padding: 12,
    gap: 10,
    marginVertical: 6,
  },
  header: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
    flexWrap: 'wrap',
    gap: 6,
  },
  headerLeft: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 8,
    flexWrap: 'wrap',
  },
  title: {
    fontSize: 13,
    fontWeight: '700',
    color: theme.colors.textMain,
  },
  loadingText: {
    fontSize: 10,
    fontStyle: 'italic',
    color: theme.colors.warning,
  },
  countText: {
    fontSize: 10,
    fontFamily: theme.typography.fontFamilyMono,
    color: theme.colors.textDim,
  },
  subtitle: {
    fontSize: 11,
    color: theme.colors.textMuted,
  },
  gridContainer: {
    alignSelf: 'center',
    backgroundColor: '#0a0f1a',
    borderWidth: 1.5,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
    overflow: 'hidden',
  },
  gridRow: {
    flexDirection: 'row',
  },
  cell: {
    borderWidth: 0.5,
    borderColor: '#1e293d',
    justifyContent: 'center',
    alignItems: 'center',
    position: 'relative',
  },
  cellVisited: {
    backgroundColor: 'rgba(14, 165, 233, 0.18)',
    borderColor: 'rgba(14, 165, 233, 0.36)',
  },
  cellObstacle: {
    backgroundColor: '#ef4444cc',
    borderColor: '#ef4444',
  },
  obstacleFill: {
    width: '100%',
    height: '100%',
    backgroundColor: '#ef4444cc',
  },
  cellRobot: {
    backgroundColor: 'rgba(34, 197, 94, 0.28)',
    borderColor: theme.colors.success,
    borderWidth: 2,
  },
  cellTarget: {
    backgroundColor: 'rgba(244, 63, 94, 0.38)',
    borderColor: '#f43f5e',
    borderWidth: 2,
  },
  robotIndicator: {
    width: '100%',
    height: '100%',
    alignItems: 'center',
    justifyContent: 'center',
    position: 'relative',
  },
  robotLabel: {
    position: 'absolute',
    top: 2,
    left: 3,
    fontSize: 9,
    fontWeight: '900',
    color: theme.colors.success,
    fontFamily: theme.typography.fontFamilyMono,
  },
  robotArrow: {
    fontWeight: '900',
    color: '#86efac',
  },
  sonarCone: {
    position: 'absolute',
    backgroundColor: '#06b6d4',
    borderRadius: 1.5,
    opacity: 0.85,
  },
  targetIndicator: {
    width: '100%',
    height: '100%',
    alignItems: 'center',
    justifyContent: 'center',
    position: 'relative',
  },
  targetRing: {
    position: 'absolute',
    width: '65%',
    height: '65%',
    borderRadius: 999,
    borderWidth: 1.5,
    borderColor: '#f43f5e',
  },
  targetCenterDot: {
    position: 'absolute',
    width: 4,
    height: 4,
    borderRadius: 2,
    backgroundColor: '#ffffff',
  },
  targetLabel: {
    position: 'absolute',
    top: 2,
    right: 3,
    fontWeight: '900',
    color: '#ffffff',
    fontFamily: theme.typography.fontFamilyMono,
  },
});

export default MazeMap;
