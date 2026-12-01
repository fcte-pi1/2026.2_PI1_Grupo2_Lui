import type { Celula, Direcao, MensagemDashboard } from "../types/telemetry";
import type { EstadoDashboard } from "./dashboardStore";

// Labirintos das tentativas guardados no próprio navegador (localStorage).
// Sobrevivem a recarregar a página e a fechar o navegador; somem com o botão
// "Limpar" ou se os dados do site forem apagados. Cada mensagem "maze" do
// carrinho marca o começo de uma tentativa nova.

export type ResultadoTentativa = "em andamento" | "completou" | "falhou" | "parado";

export interface LabirintoSalvo {
  id: number; // instante em que a tentativa começou (ms)
  atualizadoEm: number;
  largura: number;
  altura: number;
  celulas: Celula[][];
  trajeto: Array<{ x: number; y: number }>;
  robo: { x: number; y: number; heading: Direcao } | null;
  resultado: ResultadoTentativa;
}

const CHAVE = "micromouse.labirintos.v1";
const MAX_TENTATIVAS = 50;

function ler(): LabirintoSalvo[] {
  try {
    const bruto = localStorage.getItem(CHAVE);
    if (!bruto) return [];
    const lista: unknown = JSON.parse(bruto);
    if (!Array.isArray(lista)) return [];
    return lista.filter(
      (t): t is LabirintoSalvo =>
        typeof t === "object" && t !== null &&
        typeof t.id === "number" && typeof t.largura === "number" && typeof t.altura === "number" &&
        Array.isArray(t.celulas) && t.celulas.length === t.altura,
    );
  } catch {
    return [];
  }
}

function gravar(lista: LabirintoSalvo[]) {
  try {
    localStorage.setItem(CHAVE, JSON.stringify(lista.slice(0, MAX_TENTATIVAS)));
  } catch {
    // Navegador sem espaço ou em modo privado: o painel ao vivo continua funcionando.
  }
}

let tentativas: LabirintoSalvo[] = ler(); // mais recente primeiro
const ouvintes = new Set<() => void>();
const avisar = () => ouvintes.forEach((o) => o());

function salvarAtual(atual: LabirintoSalvo) {
  tentativas = [atual, ...tentativas.filter((t) => t.id !== atual.id)];
  gravar(tentativas);
  avisar();
}

function copiarDoPainel(base: LabirintoSalvo, e: EstadoDashboard): LabirintoSalvo {
  return {
    ...base,
    atualizadoEm: Date.now(),
    largura: e.largura,
    altura: e.altura,
    celulas: e.celulas,
    trajeto: e.trajeto,
    robo: e.robo,
  };
}

export const labirintosSalvos = {
  getState: () => tentativas,
  subscribe(ouvinte: () => void) {
    ouvintes.add(ouvinte);
    return () => ouvintes.delete(ouvinte);
  },

  // Tentativa mais recente, para redesenhar o mapa depois de recarregar a página.
  ultima: (): LabirintoSalvo | null => tentativas[0] ?? null,

  acompanhar(msg: MensagemDashboard, e: EstadoDashboard) {
    const atual = tentativas[0];
    if (msg.type === "maze") {
      salvarAtual(copiarDoPainel({
        id: Date.now(), atualizadoEm: Date.now(), largura: e.largura, altura: e.altura,
        celulas: e.celulas, trajeto: [], robo: null, resultado: "em andamento",
      }, e));
      return;
    }
    if (!atual || atual.resultado !== "em andamento") return;
    if (msg.type === "cell" || msg.type === "position") {
      salvarAtual(copiarDoPainel(atual, e));
      return;
    }
    if (msg.type === "telemetry") {
      const resultado: ResultadoTentativa | null =
        msg.robot_state === "FINISHED" ? "completou" :
        msg.robot_state === "ERROR" ? "falhou" :
        msg.robot_state === "STOPPED" && atual.trajeto.length > 0 ? "parado" : null;
      if (resultado) salvarAtual({ ...copiarDoPainel(atual, e), resultado });
    }
  },

  limpar() {
    tentativas = [];
    gravar(tentativas);
    avisar();
  },
};
