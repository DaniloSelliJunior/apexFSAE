// Lista os setups salvos em Downloads (apexfsae_setup_*.json) e devolve o escolhido.
// Não usa o seletor de arquivos nativo: no Linux ele depende de um portal do sistema que nem
// sempre existe. Para trazer um setup de outra pessoa, basta colocar o .json em Downloads.
import { useEffect, useRef, useState } from 'react';
import { api, type SetupEntry } from '../lib/api';
import type { SetupFile } from '../types/telemetry';

/** Confere e converte o JSON de um arquivo de setup. */
export function parseSetup(text: string, file: string): SetupFile {
  const data = JSON.parse(text);
  if (data?.format !== 'apexfsae-setup' || typeof data.vehicle !== 'object') {
    throw new Error(`${file} não é um arquivo de setup do ApexFSAE.`);
  }
  return data as SetupFile;
}

interface Props {
  label: string;
  className: string;
  onPick: (s: SetupFile, file: string) => void;
  onError: (msg: string) => void;
  /** Lado em que o menu abre. */
  align?: 'left' | 'right';
}

export function SetupPicker({ label, className, onPick, onError, align = 'left' }: Props) {
  const [open, setOpen] = useState(false);
  const [items, setItems] = useState<SetupEntry[] | null>(null);
  const box = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!open) return;
    setItems(null);
    api.listSetups().then(setItems, (e) => {
      onError(String(e));
      setOpen(false);
    });
    const close = (ev: MouseEvent) => {
      if (box.current && !box.current.contains(ev.target as Node)) setOpen(false);
    };
    window.addEventListener('mousedown', close);
    return () => window.removeEventListener('mousedown', close);
  }, [open, onError]);

  const pick = (e: SetupEntry) => {
    setOpen(false);
    api
      .loadSetup(e.file)
      .then((txt) => onPick(parseSetup(txt, e.file), e.file))
      .catch((x) => onError(String(x instanceof Error ? x.message : x)));
  };

  return (
    <div ref={box} className="relative">
      <button className={className} onClick={() => setOpen((o) => !o)}>
        {label}
      </button>
      {open && (
        <div
          className={`absolute top-full z-20 mt-1 max-h-80 w-72 overflow-y-auto rounded border border-slate-700 bg-[var(--surface)] py-1 shadow-lg ${
            align === 'right' ? 'right-0' : 'left-0'
          }`}
        >
          {items === null && <p className="px-3 py-2 text-[11px] text-slate-500">Procurando…</p>}
          {items?.length === 0 && (
            <p className="px-3 py-2 text-[11px] leading-4 text-slate-500">
              Nenhum setup salvo em Downloads. Use “Salvar” ou coloque lá um arquivo apexfsae_setup_*.json.
            </p>
          )}
          {items?.map((e) => (
            <button
              key={e.file}
              onClick={() => pick(e)}
              className="block w-full px-3 py-1.5 text-left text-xs text-slate-200 hover:bg-slate-800"
            >
              {e.name}
              <span className="block text-[10px] text-slate-500">
                {e.file}
                {e.saved_at && ` · ${new Date(e.saved_at).toLocaleString('pt-BR')}`}
              </span>
            </button>
          ))}
        </div>
      )}
    </div>
  );
}
