import React from 'react';
import { View, Text, StyleSheet } from 'react-native';
import { theme } from '../theme';

export interface MapLegendProps {
  showHeatmap?: boolean;
}

export const MapLegend: React.FC<MapLegendProps> = ({ showHeatmap = true }) => {
  return (
    <View testID="map-legend" style={styles.container}>
      <View style={styles.legendItem}>
        <View style={styles.cellA} />
        <Text style={styles.label}>
          <Text style={styles.bold}>A:</Text> Robot Cell
        </Text>
      </View>

      <View style={styles.legendItem}>
        <View style={styles.cellB} />
        <Text style={styles.label}>
          <Text style={styles.bold}>B:</Text> Destination
        </Text>
      </View>

      <View style={styles.legendItem}>
        <View style={styles.cellVisited} />
        <Text style={styles.label}>Visited Path</Text>
      </View>

      <View style={styles.legendItem}>
        <View style={styles.wallDot} />
        <Text style={styles.label}>Walls / Obstacles</Text>
      </View>

      <View style={styles.legendItem}>
        <View style={styles.sonarCone} />
        <Text style={styles.label}>Sonar Cones</Text>
      </View>

      {showHeatmap && (
        <View testID="heatmap-legend" style={styles.legendItem}>
          <View style={styles.heatmapDot} />
          <Text style={styles.label}>Heatmap</Text>
        </View>
      )}
    </View>
  );
};

const styles = StyleSheet.create({
  container: {
    flexDirection: 'row',
    flexWrap: 'wrap',
    alignItems: 'center',
    justifyContent: 'center',
    gap: 12,
    paddingVertical: 8,
    paddingHorizontal: 12,
    backgroundColor: theme.colors.bgSurface,
    borderWidth: 1,
    borderColor: theme.colors.borderSubtle,
    borderRadius: theme.radius.sm,
  },
  legendItem: {
    flexDirection: 'row',
    alignItems: 'center',
    gap: 6,
  },
  cellA: {
    width: 12,
    height: 12,
    borderRadius: 2,
    backgroundColor: 'rgba(34, 197, 94, 0.4)',
    borderWidth: 1.5,
    borderColor: theme.colors.success,
  },
  cellB: {
    width: 12,
    height: 12,
    borderRadius: 2,
    backgroundColor: 'rgba(244, 63, 94, 0.4)',
    borderWidth: 1.5,
    borderColor: '#f43f5e',
  },
  cellVisited: {
    width: 12,
    height: 12,
    borderRadius: 2,
    backgroundColor: 'rgba(14, 165, 233, 0.25)',
    borderWidth: 1,
    borderColor: 'rgba(14, 165, 233, 0.6)',
  },
  wallDot: {
    width: 12,
    height: 12,
    borderRadius: 2,
    backgroundColor: '#ef4444cc',
    borderWidth: 1,
    borderColor: '#ef4444',
  },
  heatmapDot: {
    width: 10,
    height: 10,
    borderRadius: 2,
    backgroundColor: 'rgba(234, 88, 12, 0.8)',
    borderWidth: 1,
    borderColor: '#ea580c',
  },
  sonarCone: {
    width: 14,
    height: 8,
    borderTopRightRadius: 8,
    borderBottomRightRadius: 8,
    backgroundColor: 'rgba(6, 182, 212, 0.36)',
    borderWidth: 1,
    borderColor: '#06b6d4',
  },
  label: {
    fontSize: 11,
    color: theme.colors.textMuted,
  },
  bold: {
    fontWeight: '700',
    color: theme.colors.textMain,
  },
});

export default MapLegend;
