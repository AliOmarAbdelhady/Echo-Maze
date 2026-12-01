import React, { useEffect, useState } from 'react';
import { useI18n } from '../i18n';

interface Decision { seq: number; t_ms: number; action: string; why: string; outcome?: string; reason?: string }
interface Props { decisions: Decision[]; scanRunning: boolean }
export function WhyFeed({ decisions, scanRunning }: Props) {
  const { t } = useI18n();
  const [open, setOpen] = useState(scanRunning);
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => { if (scanRunning) setOpen(true); }, [scanRunning]);
  useEffect(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(timer);
  }, []);
  function timeAgo(timestamp: number, current: number) {
    const seconds = Math.max(0, Math.floor((current - timestamp) / 1000));
    if (seconds < 2) return t('why.justNow');
    if (seconds < 60) return t('why.secondsAgo', { n: seconds });
    const minutes = Math.floor(seconds / 60);
    return t('why.minutesAgo', { n: minutes });
  }
  const newestFirst = [...decisions].sort((a, b) => b.t_ms - a.t_ms || b.seq - a.seq);
  return <section data-testid="why-feed" style={styles.panel}>
    <button type="button" aria-expanded={open} onClick={() => setOpen(value => !value)} style={styles.toggle}>
      <span>{t('why.title')}</span><span style={styles.toggleHint}>{open ? t('why.hide') : t('why.show')} {t('why.decisionHistory')}</span>
    </button>
    {open && (newestFirst.length ? <ol style={styles.list}>
      {newestFirst.map(decision => <li key={decision.seq} data-testid="why-row" style={styles.row}>
        <strong style={styles.action}>{decision.action.replaceAll('_', ' ')}</strong>
        <span style={styles.explanation}>{decision.why || decision.reason || t('why.noExplanation')}</span>
        <time style={styles.time} dateTime={new Date(decision.t_ms).toISOString()}>{timeAgo(decision.t_ms, now)}</time>
      </li>)}
    </ol> : <div style={styles.empty}>{t('why.empty')}</div>)}
  </section>;
}

const styles: Record<string, React.CSSProperties> = {
  panel:{display:'flex',flexDirection:'column',gap:8,border:'1px solid var(--color-border-subtle)',borderRadius:'var(--radius-md)',background:'var(--color-bg-card)',padding:'10px 12px'},
  toggle:{display:'flex',alignItems:'center',justifyContent:'space-between',gap:12,padding:0,border:0,background:'transparent',color:'var(--color-text-main)',fontWeight:800,textAlign:'left',cursor:'pointer'},
  toggleHint:{fontSize:11,fontWeight:500,color:'var(--color-text-muted)'},
  list:{display:'flex',flexDirection:'column',gap:6,listStyle:'none',padding:0,margin:0},
  row:{display:'grid',gridTemplateColumns:'minmax(90px, 0.7fr) minmax(0, 2fr) auto',gap:10,alignItems:'baseline',borderTop:'1px solid var(--color-border-subtle)',paddingTop:8,fontSize:12},
  action:{color:'var(--color-accent)',textTransform:'capitalize'},explanation:{color:'var(--color-text-main)',overflowWrap:'anywhere'},time:{color:'var(--color-text-dim)',whiteSpace:'nowrap',fontSize:11},empty:{color:'var(--color-text-muted)',fontSize:12,padding:'8px 0'},
};
