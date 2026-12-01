// EchoMaze Cockpit Design Tokens for Mobile (parities apps/web/src/theme.css)

export const theme = {
  colors: {
    bgBase: '#090d16',
    bgSurface: '#111827',
    bgCard: '#151d2e',
    bgCardHover: '#1b263b',
    border: '#1f293d',
    borderSubtle: '#2d3b55',
    borderActive: '#0ea5e9',

    textMain: '#f8fafc',
    textMuted: '#94a3b8',
    textDim: '#64748b',

    primary: '#0ea5e9',
    primaryHover: '#0284c7',
    primarySubtle: 'rgba(14, 165, 233, 0.12)',
    primaryBorder: 'rgba(14, 165, 233, 0.36)',

    success: '#10b981',
    successBg: 'rgba(16, 185, 129, 0.12)',
    successBorder: '#10b981',

    warning: '#f59e0b',
    warningBg: 'rgba(245, 158, 11, 0.12)',
    warningBorder: '#f59e0b',

    danger: '#ef4444',
    dangerBg: 'rgba(239, 68, 68, 0.15)',
    dangerBorder: '#dc2626',

    accent: '#f43f5e',
    accentBg: 'rgba(244, 63, 94, 0.15)',
    accentBorder: 'rgba(244, 63, 94, 0.4)',
  },
  radius: {
    sm: 6,
    md: 10,
    lg: 14,
    xl: 18,
  },
  typography: {
    fontFamilyBase: 'System',
    fontFamilyMono: 'Courier',
    sizes: {
      xs: 10,
      sm: 12,
      base: 14,
      md: 16,
      lg: 18,
      xl: 20,
      xxl: 24,
    },
  },
  touch: {
    minTargetSize: 44,
  },
};

export const lightTheme = {
  ...theme,
  colors: {
    ...theme.colors,
    bgBase: '#f8fafc',
    bgSurface: '#ffffff',
    bgCard: '#f1f5f9',
    bgCardHover: '#e2e8f0',
    border: '#cbd5e1',
    borderSubtle: '#e2e8f0',
    textMain: '#0f172a',
    textMuted: '#475569',
    textDim: '#94a3b8',
  },
};

export default theme;
