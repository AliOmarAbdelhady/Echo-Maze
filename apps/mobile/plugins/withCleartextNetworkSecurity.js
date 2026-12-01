const fs = require('fs');
const path = require('path');
const {
  AndroidConfig,
  withAndroidManifest,
  withDangerousMod,
} = require('expo/config-plugins');

const NETWORK_SECURITY_CONFIG = `<?xml version="1.0" encoding="utf-8"?>
<network-security-config>
  <!-- Robot WebSocket (ws://) and assistant/gateway HTTP (http://) run on arbitrary LAN IPs. -->
  <base-config cleartextTrafficPermitted="true">
    <trust-anchors>
      <certificates src="system" />
    </trust-anchors>
  </base-config>
</network-security-config>
`;

/**
 * Ensures Android release and debug builds allow cleartext ws:// / http://
 * traffic to arbitrary LAN IPs across `expo prebuild` runs.
 */
function withCleartextNetworkSecurity(config) {
  config = withAndroidManifest(config, (mod) => {
    const mainApp = AndroidConfig.Manifest.getMainApplicationOrThrow(mod.modResults);
    mainApp.$['android:usesCleartextTraffic'] = 'true';
    mainApp.$['android:networkSecurityConfig'] = '@xml/network_security_config';
    return mod;
  });

  config = withDangerousMod(config, [
    'android',
    async (mod) => {
      const xmlDir = path.join(
        mod.modRequest.platformProjectRoot,
        'app',
        'src',
        'main',
        'res',
        'xml',
      );
      fs.mkdirSync(xmlDir, { recursive: true });
      fs.writeFileSync(
        path.join(xmlDir, 'network_security_config.xml'),
        NETWORK_SECURITY_CONFIG,
        'utf8',
      );
      return mod;
    },
  ]);

  return config;
}

module.exports = withCleartextNetworkSecurity;
