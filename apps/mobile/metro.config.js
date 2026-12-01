const { getDefaultConfig } = require('expo/metro-config');
const path = require('path');

const projectRoot = __dirname;
const monorepoRoot = path.resolve(projectRoot, '../..');

const config = getDefaultConfig(projectRoot);

config.watchFolders = [monorepoRoot];
// Resolve the pure workspace parser directly from TS source; no generated dist required.
config.resolver.extraNodeModules = {
  ...(config.resolver.extraNodeModules || {}),
  '@rc-car/assistant-core': path.resolve(monorepoRoot, 'packages/assistant-core/src'),
};
config.resolver.nodeModulesPaths = [
  path.resolve(projectRoot, 'node_modules'),
  path.resolve(monorepoRoot, 'node_modules'),
];

module.exports = config;
