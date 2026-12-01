module.exports = {
  preset: 'jest-expo',
  testMatch: ['**/__tests__/**/*.test.ts?(x)'],
  clearMocks: true,
  transformIgnorePatterns: [
    'node_modules/(?!((\\.pnpm/[^/]+/node_modules/)?(@react-native/js-polyfills|@react-native(-community)?|react-native|jest-expo|expo[^/]*|@expo)/))',
  ],
};
