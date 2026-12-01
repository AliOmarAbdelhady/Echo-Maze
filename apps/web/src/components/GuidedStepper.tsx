import React from 'react';
import { Check, MapPin } from 'lucide-react';
import { useI18n } from '../i18n';

interface GuidedStepperProps {
  robotState: string;
  hasPlacedRobot: boolean;
  activeMode: string;
  stage: string;
  placeRow: number;
  setPlaceRow: (val: number) => void;
  placeCol: number;
  setPlaceCol: (val: number) => void;
  placeHeading: number;
  setPlaceHeading: (val: number) => void;
  maxRows: number;
  maxCols: number;
  onPlaceRobot: () => void;
  onArmToggle: () => void;
  placeMsg: string;
  isPlacing?: boolean;
}

export const GuidedStepper: React.FC<GuidedStepperProps> = ({
  robotState,
  hasPlacedRobot,
  activeMode,
  stage,
  placeRow,
  setPlaceRow,
  placeCol,
  setPlaceCol,
  placeHeading,
  setPlaceHeading,
  maxRows,
  maxCols,
  onPlaceRobot,
  onArmToggle,
  placeMsg,
  isPlacing = false,
}) => {
  const { t } = useI18n();
  const isArmed = robotState === 'ARMED';

  // Step 1: Place robot
  // Marked complete if motors are armed, or if the user placed the robot
  const step1Done = isArmed || hasPlacedRobot;
  const step1Active = !isArmed && !hasPlacedRobot;

  // Step 2: Arm motors
  const step2Done = isArmed;
  const step2Active = !isArmed && hasPlacedRobot;

  // Step 3: Choose what to do
  const activeStages = ['EXPLORING', 'TRACKING_PATH', 'NAVIGATING', 'SPEED_RUN', 'ARRIVED', 'ESCAPED', 'SOLVED', 'COMPLETED'];
  const step3Done = activeStages.includes(stage) || (isArmed && activeMode === 'MANUAL');
  const step3Active = isArmed && !activeStages.includes(stage);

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
      {/* 3 Step Indicator Header */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(180px, 1fr))',
          gap: 10,
        }}
      >
        {/* Step 1 Pill */}
        <div
          data-testid="step-place-robot"
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: 10,
            padding: '8px 12px',
            borderRadius: 'var(--radius-sm)',
            backgroundColor: step1Active
              ? 'var(--color-primary-subtle)'
              : step1Done
              ? 'var(--color-success-bg)'
              : 'var(--color-bg-card)',
            border: `1.5px solid ${
              step1Active
                ? 'var(--color-primary)'
                : step1Done
                ? 'var(--color-success)'
                : 'var(--color-border-subtle)'
            }`,
            boxShadow: step1Active ? 'var(--shadow-glow-primary)' : 'none',
            transition: 'all 0.2s ease',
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
              backgroundColor: step1Done
                ? 'var(--color-success)'
                : step1Active
                ? 'var(--color-primary)'
                : 'var(--color-border-subtle)',
              color: '#090d16',
            }}
          >
            {step1Done ? <Check size={16} strokeWidth={3} /> : '1'}
          </div>
          <div>
            <div
              style={{
                fontSize: 13,
                fontWeight: step1Active ? 700 : 600,
                color: step1Active
                  ? 'var(--color-primary)'
                  : step1Done
                  ? 'var(--color-success)'
                  : 'var(--color-text-muted)',
              }}
            >
              {t('stepper.placeRobot')}
            </div>
            <div style={{ fontSize: 11, color: 'var(--color-text-dim)' }}>
              {step1Done ? t('stepper.positionConfirmed') : step1Active ? t('stepper.nextValidStep') : t('stepper.standby')}
            </div>
          </div>
        </div>

        {/* Step 2 Pill */}
        <div
          data-testid="step-arm-motors"
          onClick={!isArmed ? onArmToggle : undefined}
          title={!isArmed ? t('stepper.armTitle') : t('stepper.armedTitle')}
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: 10,
            padding: '8px 12px',
            borderRadius: 'var(--radius-sm)',
            backgroundColor: step2Active
              ? 'var(--color-primary-subtle)'
              : step2Done
              ? 'var(--color-success-bg)'
              : 'var(--color-bg-card)',
            border: `1.5px solid ${
              step2Active
                ? 'var(--color-primary)'
                : step2Done
                ? 'var(--color-success)'
                : 'var(--color-border-subtle)'
            }`,
            boxShadow: step2Active ? 'var(--shadow-glow-primary)' : 'none',
            transition: 'all 0.2s ease',
            cursor: !isArmed ? 'pointer' : 'default',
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
              backgroundColor: step2Done
                ? 'var(--color-success)'
                : step2Active
                ? 'var(--color-primary)'
                : 'var(--color-border-subtle)',
              color: '#090d16',
            }}
          >
            {step2Done ? <Check size={16} strokeWidth={3} /> : '2'}
          </div>
          <div>
            <div
              style={{
                fontSize: 13,
                fontWeight: step2Active ? 700 : 600,
                color: step2Active
                  ? 'var(--color-primary)'
                  : step2Done
                  ? 'var(--color-success)'
                  : 'var(--color-text-muted)',
              }}
            >
              {t('stepper.armMotors')}
            </div>
            <div style={{ fontSize: 11, color: 'var(--color-text-dim)' }}>
              {step2Done ? t('stepper.motorsActive') : step2Active ? t('stepper.clickArmBelow') : t('stepper.placeFirst')}
            </div>
          </div>
        </div>

        {/* Step 3 Pill */}
        <div
          data-testid="step-choose-mode"
          style={{
            display: 'flex',
            alignItems: 'center',
            gap: 10,
            padding: '8px 12px',
            borderRadius: 'var(--radius-sm)',
            backgroundColor: step3Active
              ? 'var(--color-primary-subtle)'
              : step3Done
              ? 'var(--color-success-bg)'
              : 'var(--color-bg-card)',
            border: `1.5px solid ${
              step3Active
                ? 'var(--color-primary)'
                : step3Done
                ? 'var(--color-success)'
                : 'var(--color-border-subtle)'
            }`,
            boxShadow: step3Active ? 'var(--shadow-glow-primary)' : 'none',
            transition: 'all 0.2s ease',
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
              backgroundColor: step3Done
                ? 'var(--color-success)'
                : step3Active
                ? 'var(--color-primary)'
                : 'var(--color-border-subtle)',
              color: '#090d16',
            }}
          >
            {step3Done ? <Check size={16} strokeWidth={3} /> : '3'}
          </div>
          <div>
            <div
              style={{
                fontSize: 13,
                fontWeight: step3Active ? 700 : 600,
                color: step3Active
                  ? 'var(--color-primary)'
                  : step3Done
                  ? 'var(--color-success)'
                  : 'var(--color-text-muted)',
              }}
            >
              {t('stepper.chooseMode')}
            </div>
            <div style={{ fontSize: 11, color: 'var(--color-text-dim)' }}>
              {step3Done ? t('stepper.modeActive') : step3Active ? t('stepper.nextValidStep') : t('stepper.armFirst')}
            </div>
          </div>
        </div>
      </div>

      {/* Place Robot Interactive Panel (Only visible before ARM) */}
      {!isArmed && (
        <div
          data-testid="place-robot"
          style={{
            display: 'flex',
            flexWrap: 'wrap',
            alignItems: 'center',
            gap: 12,
            padding: '10px 14px',
            backgroundColor: 'var(--color-bg-card)',
            border: '1px solid var(--color-border-subtle)',
            borderRadius: 'var(--radius-sm)',
            fontSize: 13,
          }}
        >
          <div style={{ display: 'flex', alignItems: 'center', gap: 6, fontWeight: 700, color: 'var(--color-text-main)' }}>
            <MapPin size={16} color="var(--color-primary)" />
            <span>{t('stepper.placePanelTitle')}</span>
          </div>

          <label style={{ display: 'flex', alignItems: 'center', gap: 4, color: 'var(--color-text-muted)' }}>
            {t('stepper.row')}
            <input
              data-testid="place-row"
              type="number"
              min={0}
              max={maxRows - 1}
              value={placeRow}
              onChange={(e) => setPlaceRow(Number(e.target.value))}
              style={{
                width: 54,
                minHeight: 34,
                padding: '4px 6px',
                borderRadius: 'var(--radius-sm)',
                backgroundColor: 'var(--color-bg-surface)',
                border: '1px solid var(--color-border-subtle)',
                color: 'var(--color-text-main)',
                fontSize: 13,
                textAlign: 'center',
              }}
            />
          </label>

          <label style={{ display: 'flex', alignItems: 'center', gap: 4, color: 'var(--color-text-muted)' }}>
            {t('stepper.col')}
            <input
              data-testid="place-col"
              type="number"
              min={0}
              max={maxCols - 1}
              value={placeCol}
              onChange={(e) => setPlaceCol(Number(e.target.value))}
              style={{
                width: 54,
                minHeight: 34,
                padding: '4px 6px',
                borderRadius: 'var(--radius-sm)',
                backgroundColor: 'var(--color-bg-surface)',
                border: '1px solid var(--color-border-subtle)',
                color: 'var(--color-text-main)',
                fontSize: 13,
                textAlign: 'center',
              }}
            />
          </label>

          <label style={{ display: 'flex', alignItems: 'center', gap: 4, color: 'var(--color-text-muted)' }}>
            {t('stepper.facing')}
            <select
              data-testid="place-heading"
              value={placeHeading}
              onChange={(e) => setPlaceHeading(Number(e.target.value))}
              style={{
                minHeight: 34,
                padding: '4px 8px',
                borderRadius: 'var(--radius-sm)',
                backgroundColor: 'var(--color-bg-surface)',
                border: '1px solid var(--color-border-subtle)',
                color: 'var(--color-text-main)',
                fontSize: 13,
              }}
            >
              <option value="0">{t('stepper.north')}</option>
              <option value="1">{t('stepper.east')}</option>
              <option value="2">{t('stepper.south')}</option>
              <option value="3">{t('stepper.west')}</option>
            </select>
          </label>

          <button
            data-testid="btn-place-robot"
            onClick={onPlaceRobot}
            disabled={isPlacing}
            style={{
              minHeight: 38,
              padding: '6px 14px',
              borderRadius: 'var(--radius-sm)',
              fontWeight: 700,
              fontSize: 13,
              backgroundColor: 'var(--color-primary)',
              color: '#090d16',
              border: 'none',
              cursor: isPlacing ? 'wait' : 'pointer',
              display: 'flex',
              alignItems: 'center',
              gap: 6,
            }}
          >
            {isPlacing ? t('stepper.placing') : t('stepper.placeButton')}
          </button>

          {placeMsg && (
            <span
              data-testid="place-robot-msg"
              style={{ color: 'var(--color-success)', fontWeight: 600, fontSize: 13 }}
            >
              {placeMsg}
            </span>
          )}

          <span style={{ color: 'var(--color-text-dim)', fontSize: 12 }}>
            {t('stepper.thenProceed')} <strong style={{ color: 'var(--color-text-muted)' }}>{t('stepper.thenArm')}</strong>
          </span>
        </div>
      )}
    </div>
  );
};
