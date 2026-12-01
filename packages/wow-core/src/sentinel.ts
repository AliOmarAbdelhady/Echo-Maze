export interface TelemetrySample { ms:number; ack:number; state:'DISARMED'|'ARMED'|'FAULT'; ticksL:number; ticksR:number; rangeMm:number; leftRangeMm?:number; rightRangeMm?:number; valid:boolean; fault:number; pwmL:number; pwmR:number; batteryMv?:number; batteryPct?:number; wheelSlip?:boolean; x?:number; y?:number; theta?:number; direction?:'FWD'|'REV'|'LEFT'|'RIGHT'|'STOP' }
export interface SentinelConfig { pwmThreshold?: number; batteryWarnV?: number }
export interface Alert { kind: 'stall' | 'battery-sag' | 'sonar-glitch' | 'link'; severity: 'warning' | 'critical'; message: string; since: number }
export function detectAnomalies(window: TelemetrySample[], cfg: SentinelConfig = {}): Alert[] {
  if (!window.length) return [];
  const samples = [...window].sort((a,b) => a.ms-b.ms), alerts: Alert[] = [];
  const add=(kind:Alert['kind'],severity:Alert['severity'],message:string,since:number)=>{if(!alerts.some(a=>a.kind===kind))alerts.push({kind,severity,message,since});};
  const pwm=cfg.pwmThreshold ?? 80, warn=cfg.batteryWarnV ?? 6.8;
  let stallStart: number | undefined, stallRange: number | undefined;
  for(const s of samples){ if(s.direction==='FWD' && Math.max(Math.abs(s.pwmL),Math.abs(s.pwmR))>pwm && s.valid){if(stallStart===undefined){stallStart=s.ms;stallRange=s.rangeMm;} else if(Math.abs(s.rangeMm-stallRange!)>15){stallStart=s.ms;stallRange=s.rangeMm;}} else { if(stallStart!==undefined && s.ms-stallStart>=600)add('stall','warning','Forward drive stalled: PWM is high and front range is unchanged.',stallStart); stallStart=undefined;stallRange=undefined; } }
  if(stallStart!==undefined && samples.at(-1)!.ms-stallStart>=600)add('stall','warning','Forward drive stalled: PWM is high and front range is unchanged.',stallStart);
  for(let i=0;i<samples.length;i++){const current=samples[i]!;if(current.batteryMv!==undefined && current.batteryMv/1000<warn)add('battery-sag','warning','Battery voltage is below the warning threshold.',current.ms);for(let j=i+1;j<samples.length && samples[j]!.ms-current.ms<=2000;j++){const next=samples[j]!;if(current.batteryMv!==undefined&&next.batteryMv!==undefined&&current.batteryMv-next.batteryMv>600&&Math.max(Math.abs(next.pwmL),Math.abs(next.pwmR))>pwm)add('battery-sag','warning','Battery voltage sagged under motor load.',next.ms);}}
  let invalid=0;for(const s of samples){invalid=s.valid?0:invalid+1;if(invalid>3){add('sonar-glitch','warning','More than three consecutive invalid sonar readings.',s.ms);break;}}
  for(let i=0;i+2<samples.length;i++){const [a,b,c]=samples.slice(i,i+3);if(a.valid&&b.valid&&c.valid&&Math.abs(b.rangeMm-a.rangeMm)>300&&c.ms-b.ms<=150&&Math.abs(c.rangeMm-a.rangeMm)<=150){add('sonar-glitch','warning','Front sonar produced a brief range spike.',b.ms);break;}}
  for(let i=1;i<samples.length;i++)if(samples[i]!.ms-samples[i-1]!.ms>500){add('link','critical','Telemetry link gap exceeded 500 ms.',samples[i-1].ms);break;}
  return alerts;
}
