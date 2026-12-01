import { useMemo, useState, useSyncExternalStore } from "react";
import { MazeMap } from "./MazeMap";
import { estadoInicial } from "../services/dashboardStore";
import { labirintosSalvos, type LabirintoSalvo, type ResultadoTentativa } from "../services/labirintosSalvos";

const COR: Record<ResultadoTentativa, string> = {
  "completou": "bg-emerald-100 text-emerald-800 dark:bg-emerald-900/50 dark:text-emerald-200",
  "falhou": "bg-red-100 text-red-800 dark:bg-red-900/50 dark:text-red-200",
  "parado": "bg-amber-100 text-amber-800 dark:bg-amber-900/50 dark:text-amber-200",
  "em andamento": "bg-sky-100 text-sky-800 dark:bg-sky-900/50 dark:text-sky-200",
};

function celulasVisitadas(t: LabirintoSalvo) {
  return t.celulas.flat().filter((c) => c.visited).length;
}

function dataHora(ms: number) {
  return new Date(ms).toLocaleString("pt-BR", { day: "2-digit", month: "2-digit", hour: "2-digit", minute: "2-digit", second: "2-digit" });
}

// Labirintos das tentativas anteriores, guardados neste navegador.
export function LabirintosSalvos() {
  const tentativas = useSyncExternalStore(labirintosSalvos.subscribe, labirintosSalvos.getState);
  const [selecionada, setSelecionada] = useState<number | null>(null);
  const escolhida = tentativas.find((t) => t.id === selecionada) ?? null;
  const estadoEscolhida = useMemo(
    () => escolhida && { ...estadoInicial(escolhida.largura, escolhida.altura), celulas: escolhida.celulas, trajeto: escolhida.trajeto, robo: escolhida.robo },
    [escolhida],
  );

  const limpar = () => {
    if (!window.confirm(`Apagar os ${tentativas.length} labirinto(s) salvos neste navegador?`)) return;
    labirintosSalvos.limpar();
    setSelecionada(null);
  };

  return (
    <section className="flex min-w-0 flex-col gap-3 rounded-2xl border border-slate-200 bg-white p-4 dark:border-slate-800 dark:bg-slate-900">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <h2 className="font-semibold text-slate-900 dark:text-white">Labirintos salvos ({tentativas.length})</h2>
        <button
          type="button"
          onClick={limpar}
          disabled={tentativas.length === 0}
          className="rounded-md border border-red-300 px-3 py-1 text-sm font-medium text-red-700 hover:bg-red-50 disabled:opacity-40 dark:border-red-800 dark:text-red-300 dark:hover:bg-red-950"
        >
          Limpar
        </button>
      </div>
      <p className="text-xs text-slate-500 dark:text-slate-400">
        Ficam guardados só neste navegador, mesmo recarregando a página.
      </p>
      {tentativas.length === 0 ? (
        <p className="text-sm text-slate-500 dark:text-slate-400">Nenhum labirinto salvo ainda.</p>
      ) : (
        <div className="grid gap-4 lg:grid-cols-[2fr_3fr]">
          <ul className="flex max-h-96 flex-col gap-1 overflow-y-auto">
            {tentativas.map((t, i) => (
              <li key={t.id}>
                <button
                  type="button"
                  onClick={() => setSelecionada(t.id === selecionada ? null : t.id)}
                  className={`flex w-full items-center justify-between gap-2 rounded-md border px-3 py-2 text-left text-sm ${
                    t.id === selecionada
                      ? "border-slate-900 bg-slate-100 dark:border-white dark:bg-slate-800"
                      : "border-slate-200 hover:bg-slate-50 dark:border-slate-700 dark:hover:bg-slate-800"
                  }`}
                >
                  <span>
                    <span className="font-medium">#{tentativas.length - i}</span> · {dataHora(t.id)} ·{" "}
                    {t.largura}x{t.altura} · {celulasVisitadas(t)} células
                  </span>
                  <span className={`rounded px-2 py-0.5 text-xs font-medium ${COR[t.resultado]}`}>{t.resultado}</span>
                </button>
              </li>
            ))}
          </ul>
          <div className="min-w-0">
            {estadoEscolhida ? (
              <MazeMap estado={estadoEscolhida} />
            ) : (
              <p className="text-sm text-slate-500 dark:text-slate-400">Clique em uma tentativa para ver o labirinto.</p>
            )}
          </div>
        </div>
      )}
    </section>
  );
}
