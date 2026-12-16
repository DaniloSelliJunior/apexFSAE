// Identidade visual da Fórmula Route, igual à do Route-Telemetry-Converter (theme.py):
// mesmo vermelho de destaque nos dois temas, mesmas superfícies e cores de texto.
// As cores de interface viram variáveis CSS (index.css as liga às classes do Tailwind); as
// cores de desenho (canvas, gráficos) são lidas daqui por quem desenha, a cada quadro.

export type ThemeName = 'escuro' | 'claro';
export type ThemeChoice = 'sistema' | ThemeName;

export const THEME_CHOICES: Record<ThemeChoice, string> = { sistema: 'Sistema', escuro: 'Escuro', claro: 'Claro' };

export interface Palette {
  // ---- interface (iguais ao conversor) ----
  bg: string;
  surface: string;
  surface2: string;
  border: string;
  primary: string;
  primaryD: string;
  accentText: string;
  onPrimary: string;
  text: string;
  muted: string;
  ok: string;
  warn: string;
  err: string;
  // ---- derivadas para a interface ----
  text2: string; // texto secundário forte
  faint: string; // rótulos discretos
  line: string; // divisórias e fundo de botão
  // ---- desenho ----
  grid: string;
  gridStrong: string;
  axisText: string;
  car: string;
  carEdge: string;
  axle: string;
  tire: string;
  cg: string;
  guide: string;
  refPath: string;
  trail: string;
  satLightness: number; // luminosidade da escala verde→vermelho (legível no fundo)
  cones: { blue: string; yellow: string; orange: string };
  /** Séries da telemetria. */
  series: { torque: string; ay: string; r: string; front: string; rear: string };
  /** Rodas FL, FR, RL, RR no gráfico Fy×α. */
  wheels: [string, string, string, string];
  /** Comparação A×B: mesmas cores dos relatórios do conversor (report.STYLES). */
  a: string;
  b: string;
  steps: string[];
}

export const PALETTES: Record<ThemeName, Palette> = {
  escuro: {
    bg: '#0C0E11',
    surface: '#151920',
    surface2: '#1C212A',
    border: '#2C3340',
    primary: '#E4002B',
    primaryD: '#9E001E',
    accentText: '#FF5A6E',
    onPrimary: '#FFFFFF',
    text: '#F2F4F7',
    muted: '#9AA4B4',
    ok: '#34D17E',
    warn: '#F5A524',
    err: '#FF6B6B',
    text2: '#D3D8E0',
    faint: '#6E7889',
    line: '#222833',
    grid: '#161A21',
    gridStrong: '#232A35',
    axisText: '#8B95A5',
    car: '#1F2530',
    carEdge: '#5B6577',
    axle: '#3A4352',
    tire: '#0C0E11',
    cg: '#F2F4F7',
    guide: '#3A4A44',
    refPath: 'rgba(34,211,238,0.6)',
    trail: 'rgba(242,244,247,0.35)',
    satLightness: 55,
    cones: { blue: '#3B82F6', yellow: '#FACC15', orange: '#FB923C' },
    series: { torque: '#FACC15', ay: '#3987E5', r: '#A78BFA', front: '#FF6B6B', rear: '#34D17E' },
    wheels: ['#60A5FA', '#22D3EE', '#FB923C', '#F472B6'],
    a: '#3987E5',
    b: '#D95926',
    steps: ['#3987E5', '#A78BFA', '#34D17E', '#F472B6', '#FACC15', '#FB7185'],
  },
  claro: {
    bg: '#F3F4F6',
    surface: '#FFFFFF',
    surface2: '#F0F2F5',
    border: '#D4D9E1',
    primary: '#E4002B',
    primaryD: '#9E001E',
    accentText: '#C00025',
    onPrimary: '#FFFFFF',
    text: '#14181F',
    muted: '#545E6E',
    ok: '#1B7A43',
    warn: '#8F5300',
    err: '#C62828',
    text2: '#2A313C',
    faint: '#7A8494',
    line: '#E2E6EC',
    grid: '#E6E9EE',
    gridStrong: '#CBD2DC',
    axisText: '#5F6979',
    car: '#DDE2E9',
    carEdge: '#5B6577',
    axle: '#8A94A4',
    tire: '#FFFFFF',
    cg: '#14181F',
    guide: '#7FA394',
    refPath: 'rgba(8,145,178,0.75)',
    trail: 'rgba(20,24,31,0.35)',
    satLightness: 42,
    cones: { blue: '#2563EB', yellow: '#CA8A04', orange: '#EA580C' },
    series: { torque: '#B7791F', ay: '#2A78D6', r: '#7C3AED', front: '#C62828', rear: '#1B7A43' },
    wheels: ['#2563EB', '#0891B2', '#EA580C', '#DB2777'],
    a: '#2A78D6',
    b: '#EB6834',
    steps: ['#2A78D6', '#7C3AED', '#1B7A43', '#DB2777', '#B7791F', '#E11D48'],
  },
};

const KEY = 'apexfsae.tema';
let active: ThemeName = 'escuro';

/** Paleta ativa (lida por quem desenha em canvas, a cada quadro). */
export function palette(): Palette {
  return PALETTES[active];
}

export function loadChoice(): ThemeChoice {
  try {
    const v = localStorage.getItem(KEY);
    if (v === 'sistema' || v === 'escuro' || v === 'claro') return v;
  } catch {
    /* armazenamento indisponível: usa o padrão */
  }
  return 'sistema';
}

export function saveChoice(c: ThemeChoice) {
  try {
    localStorage.setItem(KEY, c);
  } catch {
    /* sem persistência: a escolha vale só nesta sessão */
  }
}

export function resolveTheme(choice: ThemeChoice): ThemeName {
  if (choice !== 'sistema') return choice;
  return window.matchMedia?.('(prefers-color-scheme: light)').matches ? 'claro' : 'escuro';
}

/** Aplica o tema: variáveis CSS no <html> e paleta de desenho. */
export function applyTheme(name: ThemeName) {
  active = name;
  const p = PALETTES[name];
  const root = document.documentElement;
  root.dataset.theme = name;
  root.style.colorScheme = name === 'escuro' ? 'dark' : 'light';
  const vars: Record<string, string> = {
    '--bg': p.bg,
    '--surface': p.surface,
    '--surface2': p.surface2,
    '--border': p.border,
    '--line': p.line,
    '--primary': p.primary,
    '--primary-d': p.primaryD,
    '--accent-text': p.accentText,
    '--on-primary': p.onPrimary,
    '--text': p.text,
    '--text2': p.text2,
    '--muted': p.muted,
    '--faint': p.faint,
    '--ok': p.ok,
    '--warn': p.warn,
    '--err': p.err,
  };
  for (const [k, v] of Object.entries(vars)) root.style.setProperty(k, v);
}
