import React from 'react';
import { useI18n } from '../i18n';

export const MapLegend: React.FC = () => {
  const { t } = useI18n();
  return (
    <div
      data-testid="map-legend"
      style={{
        display: 'flex',
        flexWrap: 'wrap',
        alignItems: 'center',
        justifyContent: 'center',
        gap: 16,
        padding: '8px 14px',
        backgroundColor: 'var(--color-bg-surface)',
        border: '1px solid var(--color-border-subtle)',
        borderRadius: 'var(--radius-sm)',
        fontSize: 11,
        color: 'var(--color-text-muted)',
      }}
    >
      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 12,
            height: 12,
            borderRadius: 2,
            backgroundColor: 'rgba(34, 197, 94, 0.4)',
            border: '1.5px solid var(--color-success)',
            display: 'inline-block',
          }}
        />
        <span><strong>A:</strong> {t('legend.robotCell')}</span>
      </div>

      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 12,
            height: 12,
            borderRadius: 2,
            backgroundColor: 'rgba(244, 63, 94, 0.4)',
            border: '1.5px solid #f43f5e',
            display: 'inline-block',
          }}
        />
        <span><strong>B:</strong> {t('legend.target')}</span>
      </div>

      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 12,
            height: 12,
            borderRadius: 2,
            backgroundColor: 'rgba(14, 165, 233, 0.25)',
            border: '1px solid rgba(14, 165, 233, 0.6)',
            display: 'inline-block',
          }}
        />
        <span>{t('legend.visited')}</span>
      </div>

      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 10,
            height: 10,
            borderRadius: '50%',
            backgroundColor: 'var(--color-danger)',
            display: 'inline-block',
          }}
        />
        <span>{t('legend.walls')}</span>
      </div>

      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 14,
            height: 0,
            borderTop: '2px dashed rgba(125, 211, 252, 0.65)',
            display: 'inline-block',
          }}
        />
        <span>{t('legend.unknown')}</span>
      </div>

      <div style={{ display: 'flex', alignItems: 'center', gap: 6 }}>
        <span
          style={{
            width: 14,
            height: 8,
            borderRadius: '0 8px 8px 0',
            backgroundColor: 'rgba(6, 182, 212, 0.35)',
            border: '1px solid #06b6d4',
            display: 'inline-block',
          }}
        />
        <span>{t('legend.sonar')}</span>
      </div>
    </div>
  );
};
