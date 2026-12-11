/**
 * Find the laptop gateway on the phone's Wi-Fi (owner report 2026-12-09: "the app is always offline").
 *
 * Why: the gateway (:8080) runs on the LAPTOP, but the app defaulted to `echomaze.local`, which is the
 * CAR's mDNS name (the car only serves the robot protocol on :5000). The laptop's address also changes
 * with DHCP, so a typed IP goes stale. When the saved host does not answer, the app probes its own /24
 * for `GET /api/status` on :8080 and switches to the first gateway that answers like EchoMaze.
 *
 * Phone address: expo-network `getIpAddressAsync()` (IPv4 of the main interface, "0.0.0.0" when unknown):
 *   https://docs.expo.dev/versions/v57.0.0/sdk/network
 *   https://app.unpkg.com/expo-network@7.1.5/files/build/Network.d.ts
 * `.local` names are only resolved by Android's resolver since late 2021 and never over VPN/mobile data
 * (https://source.android.com/docs/core/ota/modular-system/dns-resolver), so the scan does not rely on mDNS.
 */

export const GATEWAY_PORT = 8080;
export const PROBE_TIMEOUT_MS = 900;
export const PROBE_CONCURRENCY = 48;

const IPV4 = /^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/;

/** Private IPv4 only (RFC 1918): never sweep a public or unknown network. */
export function isPrivateIpv4(ip: string): boolean {
  const m = IPV4.exec(ip || '');
  if (!m) return false;
  const [a, b] = [Number(m[1]), Number(m[2])];
  if ([m[1], m[2], m[3], m[4]].some((p) => Number(p) > 255)) return false;
  return a === 10 || (a === 172 && b >= 16 && b <= 31) || (a === 192 && b === 168);
}

/** The other 253 hosts of the phone's /24, nearest addresses first (home routers hand out low numbers). */
export function subnetCandidates(phoneIp: string): string[] {
  if (!isPrivateIpv4(phoneIp)) return [];
  const parts = phoneIp.split('.').map(Number);
  const prefix = parts.slice(0, 3).join('.');
  const self = parts[3];
  const hosts: number[] = [];
  for (let h = 1; h <= 254; h++) if (h !== self) hosts.push(h);
  hosts.sort((x, y) => Math.abs(x - self) - Math.abs(y - self) || x - y);
  return hosts.map((h) => `${prefix}.${h}`);
}

/** True when `host` answers /api/status like the EchoMaze gateway. */
export async function probeGateway(host: string, fetchFn: typeof fetch, timeoutMs = PROBE_TIMEOUT_MS): Promise<boolean> {
  const controller = typeof AbortController !== 'undefined' ? new AbortController() : null;
  const timer = setTimeout(() => controller?.abort(), timeoutMs);
  try {
    const res = await Promise.race([
      fetchFn(`http://${host}:${GATEWAY_PORT}/api/status`, controller ? { signal: controller.signal } : undefined),
      new Promise<null>((resolve) => setTimeout(() => resolve(null), timeoutMs + 50)),
    ]);
    if (!res || !res.ok) return false;
    const body = await res.json();
    return Boolean(body && typeof body === 'object' && 'robot_state' in body && 'armed' in body);
  } catch {
    return false;
  } finally {
    clearTimeout(timer);
  }
}

/** First gateway found on the phone's /24, or null. Stops early once one answers. */
export async function discoverGateway(
  phoneIp: string,
  fetchFn: typeof fetch,
  opts: { concurrency?: number; timeoutMs?: number; isCancelled?: () => boolean } = {},
): Promise<string | null> {
  const queue = subnetCandidates(phoneIp);
  const concurrency = opts.concurrency ?? PROBE_CONCURRENCY;
  let found: string | null = null;
  const worker = async () => {
    while (!found && queue.length && !opts.isCancelled?.()) {
      const host = queue.shift() as string;
      if (await probeGateway(host, fetchFn, opts.timeoutMs)) found = found ?? host;
    }
  };
  await Promise.all(Array.from({ length: Math.min(concurrency, queue.length) }, worker));
  return found;
}
