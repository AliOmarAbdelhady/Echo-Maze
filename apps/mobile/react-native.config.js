// pnpm monorepo: expo's own react-native.config.js android section gets dropped
// during gradle autolinking resolution, which falls back to the (wrong)
// `expo.core` build.gradle namespace. Force the correct Kotlin package.
module.exports = {
  dependencies: {
    expo: {
      platforms: {
        android: {
          packageImportPath: 'import expo.modules.ExpoModulesPackage;',
          packageInstance: 'new ExpoModulesPackage()',
        },
      },
    },
  },
};
