import { useEffect, useState } from "react";
import { MissionControl } from "../components/MissionControl";
import { BluetoothPanel } from "../components/BluetoothPanel";
import { useDashboard } from "../hooks/useDashboard";
import { dashboardStore } from "../services/dashboardStore";
import { connectTelemetry } from "../services/websocket";
import { adaptarPacoteFirmware } from "../services/adaptadorFirmware";
import { iniciarSimulador } from "../services/simulador";
import { MazeLegend, MazeMap } from "../components/MazeMap";
import { BatteryAlert, RobotStateBadge, StatusPanel } from "../components/StatusPanel";
import { SessionOverview } from "../components/SessionOverview";
import { LabirintosSalvos } from "../components/LabirintosSalvos";
import { labirintosSalvos } from "../services/labirintosSalvos";
import type { Sessao } from "../services/api";
import type { MensagemDashboard } from "../types/telemetry";

type Fonte = "ws" | "simulador";

const TAMANHOS = [
  { rotulo: "4x4", largura: 4, altura: 4 },
  { rotulo: "8x4", largura: 8, altura: 4 },
  { rotulo: "12x4", largura: 12, altura: 4 },
];

const TIPOS = ["maze", "cell", "position", "telemetry", "bt_telemetry_test", "bt_link_status"];

function ehMensagemDashboard(data: unknown): data is MensagemDashboard {
  return typeof data === "object" && data !== null && TIPOS.includes((data as { type?: string }).type ?? "");
}

interface DashboardProps {
  diagnosticOnly?: boolean;
  semBanco?: boolean;
  onAbrirHistorico: () => void;
  sessoes: Sessao[] | null;
  erroSessoes: string | null;
  carregandoSessoes: boolean;
  versaoSessoes: number;
  onAtualizarSessoes: () => void;
}

export function Dashboard({
  diagnosticOnly=false,
  semBanco=false,
  onAbrirHistorico,
  sessoes,
  erroSessoes,
  carregandoSessoes,
  versaoSessoes,
  onAtualizarSessoes,
}: DashboardProps) {
  const estado = useDashboard();
  // ?fonte=simulador na URL já abre em modo simulação
  const [fonte, setFonte] = useState<Fonte>(() =>
    new URLSearchParams(window.location.search).get("fonte") === "simulador" ? "simulador" : "ws",
  );
  const [tamanho, setTamanho] = useState(1);
  const [rodada, setRodada] = useState(0);
  const tamanhoSimulado=fonte==="simulador"?tamanho:0;

  useEffect(() => {
    const { largura, altura } = TAMANHOS[tamanhoSimulado];
    dashboardStore.reset(largura, altura);

    if (fonte === "simulador") {
      return iniciarSimulador({ largura, altura }, dashboardStore.dispatch);
    }
    const ultima = labirintosSalvos.ultima();
    if (ultima) dashboardStore.restaurar(ultima);
    const aplicar = (mensagem: MensagemDashboard) => {
      dashboardStore.dispatch(mensagem);
      labirintosSalvos.acompanhar(mensagem, dashboardStore.getState());
    };
    const socket = connectTelemetry((data) => {
      if (typeof data === "object" && data !== null && !Array.isArray(data)) {
        const packet = data as Record<string, unknown>;
        // Eventos persistidos atualizam o resumo e os últimos diagnósticos sem
        // manter uma segunda cópia de sessão dentro do dashboardStore.
        if (["event_recorded", "session_finished", "session_started"].includes(String(packet.type ?? ""))) {
          onAtualizarSessoes();
          return;
        }
        // MazeMap do firmware compartilha robot + cell em um único pacote.
        const adaptadas = adaptarPacoteFirmware(data, dashboardStore.getState().altura);
        if (adaptadas) {
          adaptadas.forEach(aplicar);
          return;
        }
      }
      if (ehMensagemDashboard(data)) aplicar(data);
    });
    return () => socket.close();
  }, [fonte, tamanhoSimulado, rodada, onAtualizarSessoes]);


  const exibindoBluetooth=fonte!=="simulador"&&(diagnosticOnly||estado.bluetoothTelemetry!==null);
  return (
    <div className="min-h-screen bg-slate-50 text-slate-800 dark:bg-slate-950 dark:text-slate-200">
      <header className="sticky top-0 z-10 flex flex-wrap items-center gap-4 border-b border-slate-200 bg-white/90 px-6 py-3 backdrop-blur dark:border-slate-800 dark:bg-slate-900/90">
        <h1 className="text-xl font-bold text-slate-900 dark:text-white">MicroMouse · Painel da corrida</h1>
        <RobotStateBadge estado={estado.estadoRobo} motivo={estado.motivoErro} />
        <div className="ml-auto flex flex-wrap items-center gap-2 text-sm">
          <button
            type="button"
            onClick={onAbrirHistorico}
            className="rounded-md border border-slate-300 px-3 py-1.5 font-medium text-slate-700 hover:bg-slate-100 dark:border-slate-700 dark:text-slate-100 dark:hover:bg-slate-800"
          >
            Histórico e diagnósticos
          </button>
          <select
            value={fonte}
            onChange={(e) => setFonte(e.target.value as Fonte)}
            className="rounded-md border border-slate-300 bg-white px-2 py-1 text-slate-900 dark:border-slate-700 dark:bg-slate-800 dark:text-slate-100"
          >
            <option value="ws">{diagnosticOnly?"Bluetooth real":"Robô (WebSocket)"}</option>
            <option value="simulador">Simulação</option>
          </select>
          {fonte==="simulador"&&<select
            value={tamanho}
            onChange={(e) => setTamanho(Number(e.target.value))}
            className="rounded-md border border-slate-300 bg-white px-2 py-1 text-slate-900 dark:border-slate-700 dark:bg-slate-800 dark:text-slate-100"
          >
            {TAMANHOS.map((t, i) => (
              <option key={t.rotulo} value={i}>
                Labirinto {t.rotulo}
              </option>
            ))}
          </select>}
          <button
            onClick={() => setRodada((r) => r + 1)}
            className="rounded-md bg-slate-900 px-3 py-1 text-white dark:bg-white dark:text-slate-900"
          >
            {fonte==="simulador"?"Reiniciar":"Reconectar painel"}
          </button>
        </div>
      </header>

      <main className="mx-auto flex max-w-7xl flex-col gap-4 p-6">
        {fonte!=="simulador"&&<MissionControl/>}
        <BatteryAlert tensao={estado.tensaoBateria} />
        <div className="grid gap-6 lg:grid-cols-[3fr_2fr]">
          <section className="flex min-w-0 flex-col gap-3 rounded-2xl border border-slate-200 bg-white p-4 dark:border-slate-800 dark:bg-slate-900">
            <h2 className="font-semibold text-slate-900 dark:text-white">
              Mapa do labirinto ({estado.largura}x{estado.altura})
            </h2>
            <MazeMap estado={estado} />
            <MazeLegend />
            {estado.robo && (
              <p className="text-sm">
                Robô na célula ({estado.robo.x}, {estado.robo.y}) · virado para {estado.robo.heading}
              </p>
            )}
          </section>
          <section className="flex min-w-0 flex-col gap-3 rounded-2xl border border-slate-200 bg-white p-4 dark:border-slate-800 dark:bg-slate-900">
            <h2 className="font-semibold text-slate-900 dark:text-white">Status e telemetria</h2>
            {exibindoBluetooth&&<BluetoothPanel compact data={estado.bluetoothTelemetry} link={estado.bluetoothLink}/>}
            <StatusPanel estado={estado} />
          </section>
        </div>

        {fonte!=="simulador"&&<LabirintosSalvos/>}

        <SessionOverview
          semBanco={semBanco}
          sessoes={sessoes}
          erroSessoes={erroSessoes}
          carregandoSessoes={carregandoSessoes}
          versaoSessoes={versaoSessoes}
          onAtualizarSessoes={onAtualizarSessoes}
        />
      </main>
    </div>
  );
}
