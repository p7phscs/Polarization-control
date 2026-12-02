#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
pola_control.py
===============

Controle automático de polarização em fibra óptica com Raspberry Pi,
conversor ADS1115 (leitura dos fotodetectores H, V, D, A) e controlador
motorizado de polarização Thorlabs MPC320 (3 paddles).

Subcomandos (detalhes e exemplos no README.md):

    serie            série temporal (H, V, D, A, S1, S2) + controle opcional (--otimizar)
    varredura        varre cada paddle e mede o impacto num detector ou em S1/S2
    varredura_geral  varre os 3 paddles medindo H, V, D, A, S1 e S2 (ida e volta)
    compensacao      compensação simples por limiar num único detector
    mover            move um paddle para uma posição absoluta

Arquitetura do subcomando ``serie``:

- Thread de AQUISIÇÃO: é a única que acessa o ADS1115. Lê H, V, D, A o mais
  rápido possível, calcula S1, S2 e o J instantâneo, e grava cada amostra na
  série temporal. Assim a série não tem buracos durante os movimentos do MPC.
- Thread de CONTROLE (só com --otimizar): é a única que comanda o MPC320. Para
  medir J, espera amostras NOVAS da thread de aquisição (posteriores ao fim da
  espera do movimento) e faz a média.
- Thread principal: imprime o estado no terminal, trata as teclas do modo
  "alternar" e encerra após --duracao.

Métrica de controle (ex.: --minimizar h, isto é, maximizar V):

    J = (V - H)/(V + H) - w * |D - A|/(D + A)          w = --peso_erro_oposto

Dois controladores (--controlador):

- adaptativo: busca de 3 pontos (centro, +passo, -passo) com passo adaptativo
  por paddle, busca multiescala perto do topo e travas HOLD / SAT_HOLD.
- simples: busca de 3 pontos com passo escolhido só por faixas de J,
  sem memória entre ciclos.

Comunicação com o MPC320 sem bloqueio: apenas move_absolute() seguido de uma
espera calculada (nunca consulta o status do hardware). A posição de cada
paddle é a última posição comandada (pos_cmd).

As leituras dos detectores são tensao = raw * fator_de_conversao (sem
subtração de offset de escuro).
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import select
import statistics
import sys
import termios
import threading
import time
import tty
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime

try:
    from tools.utils import get_port
except Exception:
    get_port = None

import ADS1x15


# Pasta padrão relativa à pasta onde o script é executado.
# No laboratório pode ser trocada com --pasta.
DEFAULT_SAVE_DIR = "medidas"
DEFAULT_ADDRS = [0x48]

MPC320_VID = 1027
MPC320_PID = 64240

EPS = 1e-9

ADS_IO_DELAY_S = 0.002
USB_IO_DELAY_S = 0.002
SAFE_FALLBACK_VELOCITY = 100

# Valores padrão que dependem do controlador escolhido em "serie".
# Cada conjunto reproduz os padrões da versão de laboratório correspondente.
PADROES_POR_CONTROLADOR = {
    "adaptativo": {
        "navg": 10,
        "step_fine_deg": 0.30,
        "opposite_error_weight": 0.25,
        "settle_mode": "auto",
        "control_hz": 20.0,
        "paddle_order": "1,3,2",
        "print_every_s": 1.0,
        "ads_io_delay_s": 0.002,
    },
    "simples": {
        "navg": 2,
        "step_fine_deg": 0.8,
        "opposite_error_weight": 0.0,
        "settle_mode": "fixo",
        "control_hz": 0.0,
        "paddle_order": "1,2,3",
        "print_every_s": 0.2,
        "ads_io_delay_s": 0.0,
    },
}

_MOVE_ERROR_SEEN = set()


# -----------------------------------------------------------------------------
# Utilitários gerais e leitura do ADS1115
# -----------------------------------------------------------------------------
def sanitize_place(place: str) -> str:
    return "".join(c if c.isalnum() or c in "-_" else "-" for c in str(place))


def _file_prefix(base: str, place: str) -> str:
    place = sanitize_place(place or "")
    return f"{base}_{place}" if place else base


def _isfinite(x) -> bool:
    try:
        return math.isfinite(float(x))
    except Exception:
        return False


def _fmt(x, fmt=".6f") -> str:
    return format(float(x), fmt) if _isfinite(x) else ""


def _import_qmi():
    from qmi.core.context import QMI_Context
    from qmi.instruments.thorlabs.mpc320 import Thorlabs_Mpc320
    from qmi.instruments.thorlabs.apt_protocol import AptChannelJogDirection
    return QMI_Context, Thorlabs_Mpc320, AptChannelJogDirection


def gain_const_from_str(gain: str):
    gain_map = {
        "6.144": ADS1x15.ADS1115.PGA_6_144V,
        "4.096": ADS1x15.ADS1115.PGA_4_096V,
        "2.048": ADS1x15.ADS1115.PGA_2_048V,
        "1.024": ADS1x15.ADS1115.PGA_1_024V,
        "0.512": ADS1x15.ADS1115.PGA_0_512V,
        "0.256": ADS1x15.ADS1115.PGA_0_256V,
    }
    if gain not in gain_map:
        raise ValueError(f"Ganho inválido: {gain}")
    return gain_map[gain]


def build_default_mapping(num_ads: int):
    if num_ads <= 1:
        return [("h", 0, 0), ("v", 0, 1), ("d", 0, 2), ("a", 0, 3)]
    return [("h", 0, 0), ("v", 0, 1), ("d", 0, 2), ("a", 0, 3), ("l", 1, 0), ("r", 1, 1)]


def init_ads_modules(bus: int, addrs: list[int], gain_const: int, datarate_idx: int):
    ads_list = []
    for addr in addrs:
        ads = ADS1x15.ADS1115(bus, addr)
        ads.setGain(gain_const)
        ads.setDataRate(datarate_idx)
        ads_list.append(ads)
    f_list = [ads.toVoltage() for ads in ads_list]
    return ads_list, f_list


def init_ads_from_args(args):
    ads_list, f_list = init_ads_modules(args.bus, args.addr, gain_const_from_str(args.gain), args.datarate_idx)
    return ads_list, f_list, build_default_mapping(len(ads_list))


def safe_read_all(ads_list, f_list, mapping, io_delay_s: float = ADS_IO_DELAY_S):
    """Lê todos os canais do mapeamento. Erros de I2C viram NaN (não derrubam o laço)."""
    out = []
    for _, ads_i, ch in mapping:
        try:
            raw = ads_list[ads_i].readADC(ch)
            out.append(float(raw * f_list[ads_i]))
        except Exception:
            out.append(float("nan"))
        if io_delay_s > 0:
            time.sleep(io_delay_s)
    return out


def safe_read_one(ads_list, f_list, mapping, det_key: str, io_delay_s: float = ADS_IO_DELAY_S):
    """Lê um único detector (usado em compensacao)."""
    for name, ads_i, ch in mapping:
        if name == det_key:
            try:
                val = ads_list[ads_i].readADC(ch) * f_list[ads_i]
                if io_delay_s > 0:
                    time.sleep(io_delay_s)
                return float(val)
            except Exception:
                if io_delay_s > 0:
                    time.sleep(io_delay_s)
                return float("nan")
    return float("nan")


def normalize_pair(x: float, y: float, eps_norm: float = 1e-12):
    s = float(x) + float(y)
    if not math.isfinite(s) or abs(s) <= eps_norm:
        return float("nan"), float("nan"), s
    return float(x) / s, float(y) / s, s


def compute_stokes_from_vals(vals: dict) -> dict:
    """
    A partir das tensões H, V, D, A calcula:
    - potências normalizadas por base: Hn = H/(H+V), Vn, Dn = D/(D+A), An;
    - somas brutas H+V e D+A;
    - Stokes normalizados S1 = (H-V)/(H+V) e S2 = (D-A)/(D+A).

    H/V e D/A são medidos em bases diferentes, por isso cada componente é
    normalizada pela soma da própria base (S0n = 1 por construção).
    """
    h = float(vals.get("h", float("nan")))
    v = float(vals.get("v", float("nan")))
    d = float(vals.get("d", float("nan")))
    a = float(vals.get("a", float("nan")))

    h_norm, v_norm, hv_sum = normalize_pair(h, v)
    d_norm, a_norm, da_sum = normalize_pair(d, a)

    s1 = (h - v) / hv_sum if _isfinite(h_norm) else float("nan")
    s2 = (d - a) / da_sum if _isfinite(d_norm) else float("nan")

    return {
        "h": h, "v": v, "d": d, "a": a,
        "h_norm": h_norm, "v_norm": v_norm, "d_norm": d_norm, "a_norm": a_norm,
        "hv_sum": hv_sum, "da_sum": da_sum,
        "s1": s1, "s2": s2,
    }


def _mean_vals(list_of_dicts):
    """Média, canal a canal, de várias leituras {h, v, d, a, ...} ignorando NaN."""
    keys = set()
    for dct in list_of_dicts:
        keys.update(dct.keys())
    out = {}
    for k in keys:
        xs = [float(dct[k]) for dct in list_of_dicts if k in dct and _isfinite(dct[k])]
        out[k] = sum(xs) / len(xs) if xs else float("nan")
    return out


# -----------------------------------------------------------------------------
# Métrica de controle e controlador de passo adaptativo
# -----------------------------------------------------------------------------
def minimize_to_control_basis(minimize_name: str) -> str:
    """
    Converte o canal que o usuário quer MINIMIZAR na base de controle correta.

    O termo principal da métrica usa a própria base (H/V ou D/A); a base
    oposta entra apenas como penalização (ver control_metric_details).

    Exemplos:
    - --minimizar h -> HV_VMAX  : minimiza H maximizando V.
    - --minimizar v -> HV_HMAX  : minimiza V maximizando H.
    - --minimizar d -> DA_AMAX  : minimiza D maximizando A.
    - --minimizar a -> DA_DMAX  : minimiza A maximizando D.
    """
    m = minimize_name.lower()

    table = {
        "h": "HV_VMAX",
        "v": "HV_HMAX",
        "d": "DA_AMAX",
        "a": "DA_DMAX",
    }

    if m not in table:
        raise ValueError(f"--minimizar inválido: {minimize_name}")
    return table[m]


def _diff_over_sum(x: float, y: float, den: float) -> float:
    return (x - y) / (den + EPS)


def _equilibrium_reward(x: float, y: float, den: float) -> float:
    """
    Retorna 1 quando x ~= y e vai para 0 quando uma das componentes domina.

    Importante:
    se a base complementar estiver sem sinal, não podemos dar reward=1 por engano.
    Nesse caso retornamos 0 para não fingir que a base está equilibrada.
    """
    if abs(den) <= EPS:
        return 0.0
    err = abs(x - y) / den
    return max(0.0, 1.0 - err)


def control_metric_details(vals: dict, basis: str, opposite_error_weight: float = 0.25):
    """
    Decompõe a métrica de controle em duas partes:

    1) score_alvo:
       - HV_VMAX: maximiza V, isto é, (V-H)/(H+V)
       - HV_HMAX: maximiza H, isto é, (H-V)/(H+V)
       - DA_DMAX: maximiza D, isto é, (D-A)/(D+A)
       - DA_AMAX: maximiza A, isto é, (A-D)/(D+A)

    2) erro_base_oposta:
       - Se o alvo está em HV, exige D ~= A:
             erro_DA = |D-A|/(D+A)
       - Se o alvo está em DA, exige H ~= V:
             erro_HV = |H-V|/(H+V)

    Métrica final:
        J_controle = score_alvo - opposite_error_weight * erro_base_oposta

    Assim, o controle ainda sobe o canal alvo, mas evita soluções que destruam
    a outra base. Use --peso_erro_oposto 0 para desligar a penalização.
    """
    h = float(vals.get("h", 0.0))
    v = float(vals.get("v", 0.0))
    d = float(vals.get("d", 0.0))
    a = float(vals.get("a", 0.0))

    hv_den = h + v
    da_den = d + a
    w = max(0.0, float(opposite_error_weight))

    if basis == "HV_VMAX":
        target_num = v - h
        target_den = hv_den
        target_score = _diff_over_sum(v, h, hv_den)
        opposite_error = 1.0 - _equilibrium_reward(d, a, da_den)
        opposite_label = "DA"

    elif basis == "HV_HMAX":
        target_num = h - v
        target_den = hv_den
        target_score = _diff_over_sum(h, v, hv_den)
        opposite_error = 1.0 - _equilibrium_reward(d, a, da_den)
        opposite_label = "DA"

    elif basis == "DA_DMAX":
        target_num = d - a
        target_den = da_den
        target_score = _diff_over_sum(d, a, da_den)
        opposite_error = 1.0 - _equilibrium_reward(h, v, hv_den)
        opposite_label = "HV"

    elif basis == "DA_AMAX":
        target_num = a - d
        target_den = da_den
        target_score = _diff_over_sum(a, d, da_den)
        opposite_error = 1.0 - _equilibrium_reward(h, v, hv_den)
        opposite_label = "HV"

    else:
        raise ValueError(
            f"Base de controle inválida: {basis}. "
            "Use apenas HV_VMAX, HV_HMAX, DA_DMAX ou DA_AMAX."
        )

    J_control = target_score - w * opposite_error

    return {
        "J_control": J_control,
        "target_score": target_score,
        "target_num": target_num,
        "target_den": target_den,
        "opposite_error": opposite_error,
        "opposite_label": opposite_label,
        "opposite_error_weight": w,
    }


def compute_control_metric(vals: dict, basis: str, opposite_error_weight: float = 0.25):
    """
    Métrica de controle COM erro ajustável da base oposta.

    Exemplo:
    - control_basis = HV_HMAX ou HV_VMAX:
      controla H/V e penaliza D != A.
    - control_basis = DA_DMAX ou DA_AMAX:
      controla D/A e penaliza H != V.
    """
    details = control_metric_details(
        vals,
        basis,
        opposite_error_weight=opposite_error_weight,
    )
    return details["J_control"], details["target_num"], details["target_den"]


def _active_signal_den(vals: dict, basis: str):
    """
    Retorna a soma da base que realmente está sendo otimizada.

    A verificação de sinal mínimo usa somente a soma da base ativa:
    H+V para HV e D+A para DA.
    """
    h = float(vals.get("h", 0.0))
    v = float(vals.get("v", 0.0))
    d = float(vals.get("d", 0.0))
    a = float(vals.get("a", 0.0))

    b = str(basis).upper()
    if b.startswith("HV"):
        return h + v, "HV"
    if b.startswith("DA"):
        return d + a, "DA"

    # Fallback conservador: usa a menor soma disponível apenas para bases desconhecidas.
    return min(h + v, d + a), "MIN"


def signal_status_from_vals(vals: dict, basis: str, signal_sum_min: float):
    den, label = _active_signal_den(vals, basis)
    ok = den == den and den >= signal_sum_min
    return ok, den, label


def signal_ok_from_vals(vals: dict, basis: str, signal_sum_min: float):
    ok, _, _ = signal_status_from_vals(vals, basis, signal_sum_min)
    return ok


def step_from_J(J: float, step_large: float, step_medium: float, step_small: float, step_fine: float):
    """
    Passo base sugerido apenas pelo valor atual de J.

    Este valor NÃO é mais o passo final quando o modo adaptativo está ligado.
    No modo inteligente, este valor funciona como teto dinâmico:
    longe do topo o teto é grande, perto do topo o teto fica pequeno.
    O passo real só cresce quando há melhora real de J.
    """
    if J > 0.97:
        return step_fine
    if J > 0.90:
        return step_small
    if J > 0.70:
        return step_medium
    return step_large


class TopAwareStepController:
    """
    Controle adaptativo do passo de cada paddle.

    Ideia central:
    - abaixo de fine_mode_J, o passo NÃO pode ficar fino demais;
      há um piso (not_top_floor_deg) para escapar de máximos locais baixos.
    - acima de fine_mode_J, passos finos são permitidos; acima de hold_min_J,
      o paddle pode entrar em HOLD.
    - o HOLD não é definitivo: se J cair em relação ao melhor J global observado,
      ele sai do HOLD e volta a compensar.
    - SAT_HOLD: ao atingir a eficiência de saturação, todos os paddles param.
    - cada paddle pode ter uma escala de passo diferente, porque o scan mostrou
      que os paddles não têm a mesma sensibilidade.
    """
    def __init__(
        self,
        min_step_deg: float = 0.05,
        max_step_deg: float = 14.0,
        shrink_factor: float = 0.55,
        grow_factor: float = 1.35,
        improve_tol_J: float = 0.0004,
        reverse_shrink_factor: float = 0.50,
        near_top_J: float = 0.985,
        near_top_grow_factor: float = 1.03,
        hold_enable: bool = True,
        hold_count_limit: int = 6,
        hold_drop_J: float = 0.006,
        reacquire_step_deg: float = 3.0,
        hold_min_J: float = 0.985,
        escape_step_deg: float = 5.0,
        fine_mode_J: float = 0.985,
        not_top_floor_deg: float = 2.0,
        paddle_step_scale: dict | None = None,
        saturation_lock_enable: bool = True,
        saturation_eff: float = 0.999,
        saturation_release_drop_J: float = 0.006,
        saturation_reacquire_step_deg: float = 2.0,
        multiscale_enable: bool = True,
        multiscale_start_J: float = 0.985,
        multiscale_steps: list[float] | None = None,
    ):
        self.min_step_deg = float(min_step_deg)
        self.max_step_deg = float(max_step_deg)
        self.shrink_factor = float(shrink_factor)
        self.grow_factor = float(grow_factor)
        self.improve_tol_J = float(improve_tol_J)
        self.reverse_shrink_factor = float(reverse_shrink_factor)
        self.near_top_J = float(near_top_J)
        self.near_top_grow_factor = float(near_top_grow_factor)
        self.hold_enable = bool(hold_enable)
        self.hold_count_limit = max(1, int(hold_count_limit))
        self.hold_drop_J = max(0.0, float(hold_drop_J))
        self.reacquire_step_deg = max(self.min_step_deg, float(reacquire_step_deg))
        self.hold_min_J = float(hold_min_J)
        self.escape_step_deg = max(self.min_step_deg, float(escape_step_deg))
        self.fine_mode_J = float(fine_mode_J)
        self.not_top_floor_deg = max(0.0, float(not_top_floor_deg))

        # SATURATION LOCK:
        # Para --minimizar h, J=(V-H)/(H+V) e eficiência alvo Vn=(J+1)/2.
        # Portanto saturation_eff=0.999 equivale a J=0.998.
        # Quando esse ponto é atingido, não faz mais sentido continuar testando
        # +step/-step, pois o próprio teste pode tirar o MPC do topo.
        self.saturation_lock_enable = bool(saturation_lock_enable)
        self.saturation_eff = max(0.500001, min(1.0, float(saturation_eff)))
        self.saturation_J = 2.0 * self.saturation_eff - 1.0
        self.saturation_release_drop_J = max(0.0, float(saturation_release_drop_J))
        self.saturation_reacquire_step_deg = max(self.min_step_deg, float(saturation_reacquire_step_deg))
        self.saturation_hold = False
        self.saturation_best_J = None

        # Busca multiescala perto do topo.
        # Importante: isto é separado de hold_min_J.
        # hold_min_J decide quando pode parar; multiscale_start_J decide quando
        # pode usar passos finos/ultrafinos para lapidar a eficiência.
        self.multiscale_enable = bool(multiscale_enable)
        self.multiscale_start_J = float(multiscale_start_J)
        if multiscale_steps is None:
            multiscale_steps = [1.0, 0.40, 0.15, 0.05]
        self.multiscale_steps = [abs(float(x)) for x in multiscale_steps if abs(float(x)) > 1e-12]
        if not self.multiscale_steps:
            self.multiscale_steps = [0.20]


        # Escalas sugeridas a partir do scan HV:
        # P1 foi o melhor eixo grosso; P2/P3 podem ser mais sensíveis em certas regiões.
        default_scale = {1: 1.0, 2: 0.60, 3: 0.70}
        if paddle_step_scale:
            default_scale.update({int(k): float(v) for k, v in paddle_step_scale.items()})
        self.paddle_step_scale = default_scale

        self.global_best_J = None
        self._state = {
            1: {"step": None, "last_dir": 0, "last_J": None, "best_J": None, "hold": False, "hold_count": 0},
            2: {"step": None, "last_dir": 0, "last_J": None, "best_J": None, "hold": False, "hold_count": 0},
            3: {"step": None, "last_dir": 0, "last_J": None, "best_J": None, "hold": False, "hold_count": 0},
        }

    @staticmethod
    def _isfinite(x):
        return x == x and x not in (float("inf"), float("-inf"))

    def _scale(self, ch: int) -> float:
        return max(0.05, float(self.paddle_step_scale.get(int(ch), 1.0)))

    def _clip_step(self, step, ch: int, ceiling=None, floor=None):
        scale = self._scale(ch)
        hi = self.max_step_deg * scale if ceiling is None else min(self.max_step_deg * scale, float(ceiling))
        lo = self.min_step_deg * scale if floor is None else max(self.min_step_deg * scale, float(floor))
        hi = max(lo, hi)
        return max(lo, min(hi, float(step)))

    def _update_best(self, st: dict, J: float):
        if not self._isfinite(J):
            return
        J = float(J)
        if st.get("best_J") is None or J > float(st["best_J"]):
            st["best_J"] = J
        if self.global_best_J is None or J > float(self.global_best_J):
            self.global_best_J = J

    def _sat_reference_J(self):
        refs = []
        if self.saturation_best_J is not None:
            refs.append(float(self.saturation_best_J))
        if self.global_best_J is not None:
            refs.append(float(self.global_best_J))
        return max(refs) if refs else None

    def _maybe_enter_saturation(self, J: float) -> bool:
        if not self.saturation_lock_enable or not self._isfinite(J):
            return False
        if float(J) < self.saturation_J:
            return False
        self.saturation_hold = True
        if self.saturation_best_J is None or float(J) > float(self.saturation_best_J):
            self.saturation_best_J = float(J)
        if self.global_best_J is None or float(J) > float(self.global_best_J):
            self.global_best_J = float(J)
        # HOLD global: nenhum paddle deve continuar fazendo teste +step/-step.
        for st2 in self._state.values():
            st2["hold"] = True
            st2["hold_count"] = 0
            st2["last_dir"] = 0
        return True

    def _release_saturation(self):
        self.saturation_hold = False
        for st2 in self._state.values():
            st2["hold"] = False
            st2["hold_count"] = 0
            st2["last_dir"] = 0

    def _drop_from_global_best(self, J: float) -> float:
        if self.global_best_J is None or not self._isfinite(J):
            return 0.0
        return float(self.global_best_J) - float(J)

    def _dynamic_limits(self, ch: int, J_center: float, scheduled_step_deg: float):
        scale = self._scale(ch)
        base_ceiling = max(float(scheduled_step_deg) * scale, self.min_step_deg * scale)

        if self._isfinite(J_center) and float(J_center) < self.fine_mode_J:
            # Antes da região fina, não deixe o passo ficar microscópico.
            floor = self.not_top_floor_deg * scale
            ceiling = max(base_ceiling, self.escape_step_deg * scale, floor)
        else:
            # Na região fina, libera passo fino mesmo que hold_min_J seja alto.
            floor = self.min_step_deg * scale
            ceiling = max(base_ceiling, floor)

        ceiling = min(ceiling, self.max_step_deg * scale)
        floor = min(floor, ceiling)
        return floor, ceiling

    def multiscale_steps_for(self, ch: int, J_center: float, scheduled_step_deg: float):
        """
        Retorna a lista de passos que serão testados neste ciclo.

        - Abaixo de multiscale_start_J: usa apenas o passo adaptativo normal.
        - Acima de multiscale_start_J: testa vários passos, do maior para o menor.

        Observação importante:
        hold_min_J NÃO bloqueia a busca fina. Assim, se você colocar
        --hold_J_min 1.0, o código não entra em HOLD, mas ainda consegue
        testar passos ultrafinos para tentar sair de 99.3--99.7%.
        """
        ch = int(ch)
        if not self.multiscale_enable or not self._isfinite(J_center):
            return [max(0.0, float(scheduled_step_deg))]

        if float(J_center) < self.multiscale_start_J:
            return [max(0.0, float(scheduled_step_deg))]

        scale = self._scale(ch)
        floor, ceiling = self._dynamic_limits(ch, J_center, scheduled_step_deg)

        # Perto do topo, libera o piso físico mínimo, independente de hold_min_J.
        fine_floor = self.min_step_deg * scale
        floor = min(floor, fine_floor)

        steps = []
        # Inclui primeiro o passo atual/adaptativo, mas depois adiciona a escada fina.
        for x in [scheduled_step_deg] + [v * scale for v in self.multiscale_steps]:
            try:
                val = abs(float(x))
            except Exception:
                continue
            if val <= 1e-12:
                continue
            val = max(fine_floor, min(float(ceiling), val))
            if all(abs(val - old) > 1e-6 for old in steps):
                steps.append(val)

        steps = sorted(steps, reverse=True)
        return steps or [max(fine_floor, min(float(ceiling), abs(float(scheduled_step_deg))))]

    def choose_step(self, ch: int, J_center: float, scheduled_step_deg: float):
        """
        Escolhe o passo usado neste teste 3-pontos.
        scheduled_step_deg vem de step_from_J, mas não é mais usado como teto rígido
        quando J ainda está baixo; isso evita prender em 96%.
        """
        ch = int(ch)
        st = self._state[ch]
        self._update_best(st, J_center)

        floor, ceiling = self._dynamic_limits(ch, J_center, scheduled_step_deg)

        current = st["step"]
        if current is None:
            current = ceiling
        current = self._clip_step(current, ch=ch, ceiling=ceiling, floor=floor)

        # Se já está na saturação, trava ANTES de medir +step/-step.
        # Isso evita o problema observado: V chega a 100%, mas o próprio teste
        # seguinte do MPC tira o sistema do máximo.
        self._maybe_enter_saturation(J_center)
        if self.saturation_lock_enable and self.saturation_hold:
            ref = self._sat_reference_J()
            sat_drop = 0.0 if ref is None or not self._isfinite(J_center) else float(ref) - float(J_center)
            if sat_drop >= self.saturation_release_drop_J:
                self._release_saturation()
                reacq = max(current, self.saturation_reacquire_step_deg * self._scale(ch), floor)
                reacq = self._clip_step(reacq, ch=ch, ceiling=ceiling, floor=floor)
                st["step"] = reacq
                return reacq, (
                    f"SAT_RELEASE drop={sat_drop:+.5f}|sat_ref={ref:.6f}"
                    f"|step={reacq:.3f}|sat_eff={self.saturation_eff:.5f}"
                )

            st["step"] = current
            return 0.0, (
                f"SAT_HOLD J={float(J_center):+.6f}|eff={(float(J_center)+1.0)/2.0:.6f}"
                f"|sat_eff={self.saturation_eff:.5f}|drop={sat_drop:+.5f}"
            )

        drop = self._drop_from_global_best(J_center)

        # Se caiu bastante do melhor J global, sai de HOLD e aumenta passo.
        if self.hold_enable and drop >= self.hold_drop_J:
            reacq = max(current, self.reacquire_step_deg * self._scale(ch), floor)
            reacq = self._clip_step(reacq, ch=ch, ceiling=ceiling, floor=floor)
            st["hold"] = False
            st["hold_count"] = 0
            st["last_dir"] = 0
            st["step"] = reacq
            return reacq, (
                f"REACQUIRE_GLOBAL drop={drop:+.5f}|global_best={self.global_best_J:.6f}"
                f"|step={reacq:.3f}|floor={floor:.3f}|ceil={ceiling:.3f}"
            )

        if self.hold_enable and st.get("hold", False):
            # HOLD só fica ativo enquanto não houver queda real do melhor valor.
            st["step"] = current
            return 0.0, (
                f"HOLD global_best={self.global_best_J:.6f}|drop={drop:+.5f}"
                f"|release_drop={self.hold_drop_J:.5f}"
            )

        st["step"] = current
        return current, (
            f"impact_step={current:.3f}|floor={floor:.3f}|ceil={ceiling:.3f}"
            f"|scale={self._scale(ch):.2f}"
        )

    def decide_from_candidates(self, ch: int, J_center: float, p_center: float,
                               candidates: list, scheduled_step_deg: float):
        """
        Decide o melhor ponto a partir de uma busca multiescala.

        candidates deve conter tuplas:
            (J, pos, dir, label, step_deg)
        em que dir = +1, -1 ou 0.
        """
        ch = int(ch)
        st = self._state[ch]
        floor, ceiling = self._dynamic_limits(ch, J_center, scheduled_step_deg)

        valid = []
        for item in candidates:
            if len(item) == 5:
                J, pos, direction, label, used_step = item
            else:
                continue
            if self._isfinite(J):
                valid.append((float(J), float(pos), int(direction), str(label), float(used_step)))

        if not valid:
            return J_center, p_center, "multiscale_no_valid"

        best_J, best_pos, best_dir, best_label, used_step = max(valid, key=lambda item: item[0])
        self._update_best(st, best_J)

        if self._maybe_enter_saturation(best_J):
            st["step"] = self._clip_step(self.min_step_deg * self._scale(ch), ch=ch, ceiling=ceiling, floor=min(floor, self.min_step_deg * self._scale(ch)))
            st["last_dir"] = 0
            st["last_J"] = best_J
            return best_J, best_pos, (
                f"CH{ch}{best_label}|MULTI_SAT_ENTER J={best_J:+.6f}"
                f"|eff={(best_J+1.0)/2.0:.6f}>=sat_eff={self.saturation_eff:.5f}"
            )

        if not self._isfinite(J_center):
            st["last_J"] = best_J
            return best_J, best_pos, f"CH{ch}{best_label}|MULTI_no_center"

        improvement = best_J - float(J_center)
        last_dir = int(st.get("last_dir", 0))
        current_step = st.get("step")
        if current_step is None:
            current_step = abs(used_step) if abs(used_step) > 1e-12 else scheduled_step_deg

        # Sem melhora real na escada inteira.
        if best_dir == 0 or improvement <= self.improve_tol_J:
            if float(J_center) < self.fine_mode_J:
                new_step = self._clip_step(max(float(current_step) * self.grow_factor, self.escape_step_deg * self._scale(ch), floor),
                                           ch=ch, ceiling=ceiling, floor=floor)
                st["step"] = new_step
                st["last_dir"] = 0
                st["last_J"] = J_center
                st["hold"] = False
                st["hold_count"] = 0
                return J_center, p_center, (
                    f"CH{ch} MULTI_low_escape|tested={len(valid)}|step->{new_step:.3f}"
                    f"|dJ={improvement:+.6f}"
                )

            # Região fina: reduza, mas só entre em HOLD se passou hold_min_J.
            fine_floor = self.min_step_deg * self._scale(ch)
            new_step = self._clip_step(max(fine_floor, float(current_step) * self.shrink_factor),
                                       ch=ch, ceiling=ceiling, floor=min(floor, fine_floor))
            st["step"] = new_step
            st["last_dir"] = 0
            st["last_J"] = J_center

            hold_note = ""
            if self.hold_enable and float(J_center) >= self.hold_min_J and new_step <= fine_floor * 1.05:
                st["hold_count"] = int(st.get("hold_count", 0)) + 1
                if st["hold_count"] >= self.hold_count_limit:
                    st["hold"] = True
                    hold_note = f"|ENTER_HOLD count={st['hold_count']}"
                else:
                    hold_note = f"|hold_count={st['hold_count']}/{self.hold_count_limit}"
            else:
                st["hold"] = False
                st["hold_count"] = 0
                if float(J_center) < self.hold_min_J:
                    hold_note = f"|NO_HOLD J<{self.hold_min_J:.3f}"

            return J_center, p_center, (
                f"CH{ch} MULTI_no_gain|tested={len(valid)}|step->{new_step:.3f}"
                f"|dJ={improvement:+.6f}{hold_note}"
            )

        # Houve melhora real.
        st["hold"] = False
        st["hold_count"] = 0

        if last_dir != 0 and best_dir != last_dir:
            new_step = self._clip_step(max(self.min_step_deg * self._scale(ch), abs(used_step) * self.reverse_shrink_factor),
                                       ch=ch, ceiling=ceiling, floor=self.min_step_deg * self._scale(ch))
            tag = "MULTI_reverse"
        else:
            grow = self.near_top_grow_factor if best_J >= self.near_top_J else self.grow_factor
            new_step = self._clip_step(max(self.min_step_deg * self._scale(ch), abs(used_step) * grow),
                                       ch=ch, ceiling=ceiling, floor=self.min_step_deg * self._scale(ch))
            tag = "MULTI_uphill"

        st["step"] = new_step
        st["last_dir"] = best_dir
        st["last_J"] = best_J
        return best_J, best_pos, (
            f"CH{ch}{best_label}|{tag}|tested={len(valid)}"
            f"|used_step={used_step:.4f}|next_step={new_step:.4f}"
            f"|dJ={improvement:+.6f}"
        )


def step_from_score(score: float, step_large: float, step_medium: float, step_small: float, step_fine: float):
    """
    Passo do controlador SIMPLES, escolhido só pelo erro = 1 - J:
    erro > 0.40 -> grande; > 0.20 -> médio; > 0.08 -> pequeno; senão fino.
    """
    err = max(0.0, 1.0 - float(score)) if _isfinite(score) else float("inf")
    if err > 0.40:
        return step_large
    if err > 0.20:
        return step_medium
    if err > 0.08:
        return step_small
    return step_fine


# -----------------------------------------------------------------------------
# Teclado e gravação de CSV
# -----------------------------------------------------------------------------
class KeyPoller:
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)

    def poll(self):
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        if dr:
            return sys.stdin.read(1)
        return None


class BufferedCsvLogger:
    """
    CSV com buffer: grava no disco a cada N linhas ou N segundos.
    É seguro para uso entre threads (uma thread escreve, outra pode fechar);
    linhas recebidas depois de close() são descartadas.
    """
    def __init__(self, save_dir: str, prefix: str, header: list[str],
                 flush_every_rows: int = 200, flush_every_s: float = 10.0):
        self.save_dir = save_dir
        self.prefix = prefix
        self.header = header
        self.flush_every_rows = max(1, int(flush_every_rows))
        self.flush_every_s = max(1.0, float(flush_every_s))
        self.filepath = None
        self._file = None
        self._writer = None
        self._buffer = deque()
        self._last_flush_t = time.monotonic()
        self._lock = threading.Lock()

    def start(self):
        os.makedirs(self.save_dir, exist_ok=True)
        timestamp = datetime.now().strftime("%d-%m-%Y_%H-%M-%S")
        self.filepath = os.path.join(self.save_dir, f"{self.prefix}_{timestamp}.csv")
        self._file = open(self.filepath, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.header)
        self._file.flush()
        self._last_flush_t = time.monotonic()
        return self

    def append(self, row):
        with self._lock:
            if self._writer is None:
                return
            self._buffer.append(row)
            now = time.monotonic()
            if len(self._buffer) >= self.flush_every_rows or (now - self._last_flush_t) >= self.flush_every_s:
                self._flush_locked(now)

    def _flush_locked(self, now=None):
        while self._buffer:
            self._writer.writerow(self._buffer.popleft())
        self._file.flush()
        self._last_flush_t = time.monotonic() if now is None else now

    def close(self):
        with self._lock:
            if self._writer is not None:
                self._flush_locked()
                self._file.close()
            self._file = None
            self._writer = None
            self._buffer.clear()


TIMESERIES_HEADER = [
    "t", "amostra", "fs_hz",
    "ten_h", "ten_v", "ten_d", "ten_a",
    "Hn", "Vn", "Dn", "An", "HVsum", "DAsum",
    "S1n", "S2n",
    "J_inst", "J_ctrl",
    "cmd_ch1", "cmd_ch2", "cmd_ch3",
    "passo_graus", "paddle", "acao",
]

CONTROLLER_HEADER = [
    "t", "amostra", "paddle", "controlador", "base",
    "J_antes", "J_depois", "passo_graus",
    "S1_antes", "S2_antes", "S1_depois", "S2_depois",
    "cmd_ch1", "cmd_ch2", "cmd_ch3",
    "acao",
]


# -----------------------------------------------------------------------------
# MPC320
# -----------------------------------------------------------------------------
def resolve_mpc_port(serial_port=None):
    if serial_port:
        return serial_port

    if get_port is not None:
        try:
            port = get_port(MPC320_VID, MPC320_PID, "MPC320")
            if port:
                return port
        except Exception:
            pass

    if os.path.exists("/dev/ttyUSB0"):
        return "/dev/ttyUSB0"

    raise RuntimeError("MPC320 não encontrado.")


def safe_set_polarisation_parameters(mpc, velocity: int):
    try:
        mpc.set_polarisation_parameters(
            velocity=int(velocity),
            home_pos=0,
            jog_step1=8,
            jog_step2=8,
            jog_step3=8,
        )
        time.sleep(USB_IO_DELAY_S)
        return int(velocity)
    except Exception:
        mpc.set_polarisation_parameters(
            velocity=int(SAFE_FALLBACK_VELOCITY),
            home_pos=0,
            jog_step1=8,
            jog_step2=8,
            jog_step3=8,
        )
        time.sleep(USB_IO_DELAY_S)
        return int(SAFE_FALLBACK_VELOCITY)


def mpc_open(serial_port: str | None = None, velocity: int = 150):
    QMI_Context, Thorlabs_Mpc320, AptChannelJogDirection = _import_qmi()

    port = resolve_mpc_port(serial_port)
    print(f"[MPC] conectando em: {port}")

    ctx = QMI_Context("mpc_context")
    ctx.start()

    mpc = Thorlabs_Mpc320(context=ctx, name="mpc", transport=port)
    mpc.open()
    time.sleep(USB_IO_DELAY_S)

    mpc.enable_channels([1, 2, 3])
    time.sleep(USB_IO_DELAY_S)

    velocity_applied = safe_set_polarisation_parameters(mpc, velocity=velocity)
    return ctx, mpc, AptChannelJogDirection, velocity_applied


def mpc_close(ctx, mpc):
    try:
        if mpc is not None:
            try:
                mpc.close()
            except Exception:
                pass
    finally:
        if ctx is not None:
            try:
                ctx.stop()
            except Exception:
                pass


def safe_move_abs(mpc, ch: int, pos_deg: float, bounds_min: float, bounds_max: float,
                  io_delay_s: float = USB_IO_DELAY_S):
    pos_deg = max(bounds_min, min(bounds_max, float(pos_deg)))
    try:
        mpc.move_absolute(ch, pos_deg)
        time.sleep(io_delay_s)
        return pos_deg
    except Exception as exc:
        # Antes o erro era engolido em silêncio. Se o MPC não aceitar o comando,
        # o usuário via apenas leituras, parecendo que o código travou.
        key = (int(ch), type(exc).__name__, str(exc)[:120])
        if key not in _MOVE_ERROR_SEEN:
            _MOVE_ERROR_SEEN.add(key)
            print(f"[MPC MOVE FALHOU] CH{ch} -> {pos_deg:.3f} deg | {type(exc).__name__}: {exc}")
        time.sleep(io_delay_s)
        return None




def compute_auto_settle_s(
    delta_deg: float,
    settle_s: float,
    settle_mode: str = "auto",
    settle_velocity_deg_s: float | None = None,
    settle_overhead_s: float = 0.05,
    settle_max_s: float = 2.0,
):
    """
    Tempo de espera após movimento do MPC.

    - modo fixed: usa exatamente settle_s.
    - modo auto: usa max(settle_s, |delta_deg| / v + overhead).

    Aqui v é a velocidade angular efetiva em graus/s. Se o valor de
    --mpc_velocity não corresponder exatamente a deg/s no driver, ajuste
    manualmente --settle_velocity_deg_s após observar o tempo real do paddle.
    """
    base = max(0.0, float(settle_s))
    mode = str(settle_mode).lower().strip()
    if mode != "auto":
        return base

    try:
        delta = abs(float(delta_deg))
    except Exception:
        delta = 0.0

    try:
        vel = float(settle_velocity_deg_s) if settle_velocity_deg_s is not None else 0.0
    except Exception:
        vel = 0.0

    if vel <= 1e-12:
        wait_s = base
    else:
        wait_s = max(base, delta / vel + max(0.0, float(settle_overhead_s)))

    if settle_max_s is not None and float(settle_max_s) > 0:
        wait_s = min(wait_s, float(settle_max_s))

    return max(0.0, wait_s)


def wait_after_mpc_move(
    old_pos: float,
    new_pos: float,
    settle_s: float,
    settle_mode: str = "auto",
    settle_velocity_deg_s: float | None = None,
    settle_overhead_s: float = 0.05,
    settle_max_s: float = 2.0,
):
    delta = abs(float(new_pos) - float(old_pos))
    wait_s = compute_auto_settle_s(
        delta_deg=delta,
        settle_s=settle_s,
        settle_mode=settle_mode,
        settle_velocity_deg_s=settle_velocity_deg_s,
        settle_overhead_s=settle_overhead_s,
        settle_max_s=settle_max_s,
    )
    if wait_s > 0:
        time.sleep(wait_s)
    return wait_s

def home_pos_blind(mpc, io_delay_s: float = USB_IO_DELAY_S):
    for ch in (1, 2, 3):
        try:
            mpc.move_absolute(ch, 0.0)
        except Exception:
            pass
        time.sleep(io_delay_s)


def move_def_blind(mpc, io_delay_s: float = USB_IO_DELAY_S):
    for ch in (1, 2, 3):
        try:
            mpc.move_absolute(ch, 80.0)
        except Exception:
            pass
        time.sleep(io_delay_s)


def wait_after_move_args(args, old_pos: float, new_pos: float):
    """Espera após um movimento usando os parâmetros de espera da linha de comando."""
    settle_v = args.settle_velocity_deg_s if args.settle_velocity_deg_s is not None else float(args.mpc_velocity)
    return wait_after_mpc_move(
        old_pos, new_pos, args.settle_s, args.settle_mode,
        settle_v, args.settle_overhead_s, args.settle_max_s,
    )


def move_and_wait(mpc, pos_cmd: dict, ch: int, target: float, args) -> bool:
    """Envia o paddle para target, atualiza pos_cmd e espera. Retorna True se o comando foi aceito."""
    old_pos = float(pos_cmd[ch])
    sent = safe_move_abs(mpc, ch, target, args.bounds_min, args.bounds_max, io_delay_s=args.usb_io_delay_s)
    if sent is None:
        return False
    pos_cmd[ch] = sent
    wait_after_move_args(args, old_pos, sent)
    return True


# -----------------------------------------------------------------------------
# Estado compartilhado entre as threads de "serie"
# -----------------------------------------------------------------------------
@dataclass
class SharedState:
    lock: threading.Lock = field(default_factory=threading.Lock)
    running: bool = True
    t_rel: float = 0.0
    sample_idx: int = 0
    sample_rate_hz: float = float("nan")
    raw_vals: dict = field(default_factory=dict)
    stokes: dict = field(default_factory=dict)
    J_inst: float = float("nan")
    # pos_cmd é escrito só pela thread de controle (atribuição de item é atômica
    # no CPython); as outras threads leem cópias.
    pos_cmd: dict = field(default_factory=lambda: {1: 90.0, 2: 90.0, 3: 90.0})
    control_basis: str | None = None
    opposite_error_weight: float = 0.0
    J_ctrl: float = float("nan")
    last_action: str = "idle"
    last_step: float = float("nan")
    last_paddle: int = 0
    ts_logger: BufferedCsvLogger | None = None
    ctrl_logger: BufferedCsvLogger | None = None

    def snapshot(self):
        with self.lock:
            return {
                "t_rel": self.t_rel,
                "sample_idx": self.sample_idx,
                "sample_rate_hz": self.sample_rate_hz,
                "raw_vals": dict(self.raw_vals),
                "stokes": dict(self.stokes),
                "J_inst": self.J_inst,
                "pos_cmd": dict(self.pos_cmd),
                "J_ctrl": self.J_ctrl,
                "last_action": self.last_action,
                "last_step": self.last_step,
                "last_paddle": self.last_paddle,
            }


def acquisition_thread_func(state: SharedState, ads_list, f_list, mapping, args, t0):
    """Thread de aquisição: única que acessa o ADS1115."""
    names = [name for name, _, _ in mapping]
    last_t = None
    while state.running:
        vals = safe_read_all(ads_list, f_list, mapping, io_delay_s=args.ads_io_delay_s)
        now = time.perf_counter()
        t_rel = now - t0
        vals_dict = dict(zip(names, vals))
        st = compute_stokes_from_vals(vals_dict)

        fs = float("nan")
        if last_t is not None and now > last_t:
            fs = 1.0 / (now - last_t)
        last_t = now

        with state.lock:
            basis = state.control_basis
            w = state.opposite_error_weight

        J_inst = float("nan")
        if basis is not None:
            try:
                J_inst, _, _ = compute_control_metric(vals_dict, basis, opposite_error_weight=w)
            except Exception:
                J_inst = float("nan")

        with state.lock:
            state.t_rel = t_rel
            state.sample_idx += 1
            state.raw_vals = vals_dict
            state.stokes = st
            state.sample_rate_hz = fs
            state.J_inst = J_inst
            sample_idx = state.sample_idx
            pos_cmd = dict(state.pos_cmd)
            J_ctrl = state.J_ctrl
            last_step = state.last_step
            last_paddle = state.last_paddle
            last_action = state.last_action
            ts_logger = state.ts_logger

        if ts_logger is not None:
            ts_logger.append([
                f"{t_rel:.6f}", sample_idx, _fmt(fs, ".3f"),
                _fmt(st["h"]), _fmt(st["v"]), _fmt(st["d"]), _fmt(st["a"]),
                _fmt(st["h_norm"]), _fmt(st["v_norm"]), _fmt(st["d_norm"]), _fmt(st["a_norm"]),
                _fmt(st["hv_sum"]), _fmt(st["da_sum"]),
                _fmt(st["s1"]), _fmt(st["s2"]),
                _fmt(J_inst), _fmt(J_ctrl),
                f"{pos_cmd[1]:.6f}", f"{pos_cmd[2]:.6f}", f"{pos_cmd[3]:.6f}",
                _fmt(last_step), last_paddle, last_action,
            ])

        if args.acq_sleep_s > 0:
            time.sleep(args.acq_sleep_s)


def measure_J_shared(state: SharedState, basis: str, opposite_error_weight: float,
                     navg: int, timeout_s: float, poll_s: float = 0.0005):
    """
    Mede J com a média de `navg` amostras NOVAS da thread de aquisição,
    isto é, amostras concluídas depois do instante desta chamada.

    Retorna (J_medio, vals_medios). J_medio é None se nenhuma amostra válida
    chegar (cada amostra tem até timeout_s para chegar).
    """
    with state.lock:
        idx = state.sample_idx

    J_list = []
    vals_list = []
    for _ in range(max(1, int(navg))):
        deadline = time.perf_counter() + max(0.0, float(timeout_s))
        vals = None
        while state.running and time.perf_counter() < deadline:
            with state.lock:
                if state.sample_idx > idx:
                    idx = state.sample_idx
                    vals = dict(state.raw_vals)
            if vals is not None:
                break
            time.sleep(poll_s)
        if vals is None:
            break
        vals_list.append(vals)
        try:
            J, _, den = compute_control_metric(vals, basis, opposite_error_weight=opposite_error_weight)
            if _isfinite(J) and _isfinite(den) and abs(den) > 1e-12:
                J_list.append(float(J))
        except Exception:
            pass

    vals_mean = _mean_vals(vals_list) if vals_list else None
    if not J_list:
        return None, vals_mean
    return sum(J_list) / len(J_list), vals_mean


# -----------------------------------------------------------------------------
# Controladores: um ciclo de otimização de UM paddle
# -----------------------------------------------------------------------------
def _cycle_result(J_before, J_after, step, action, vals_before, vals_after):
    return {
        "J_antes": J_before, "J_depois": J_after, "passo": step, "acao": action,
        "vals_antes": vals_before or {}, "vals_depois": vals_after or {},
    }


def optimize_paddle_adaptive(mpc, pos_cmd, measure, ch, args, adaptive_stepper, safe_no_move):
    """
    Controlador ADAPTATIVO (busca de 3 pontos obrigatória):
      centro -> +passo -> -passo   e vai para a posição de maior J.
    Perto do topo testa uma escada de passos (busca multiescala), voltando ao
    centro entre uma escala e outra. O passo e as travas HOLD / SAT_HOLD são
    decididos por TopAwareStepController.

    `measure()` devolve (J_medio, vals_medios) a partir de amostras novas.
    """
    J_center, vals_center = measure()
    if J_center is None:
        return _cycle_result(None, None, 0.0, "no_data", vals_center, vals_center)

    base_step_deg = step_from_J(J_center, args.step_large_deg, args.step_medium_deg,
                                args.step_small_deg, args.step_fine_deg)
    if adaptive_stepper is not None:
        step_deg, pre_note = adaptive_stepper.choose_step(ch, J_center, base_step_deg)
    else:
        step_deg = base_step_deg
        pre_note = "fixed_step"

    if safe_no_move:
        return _cycle_result(J_center, J_center, step_deg, f"safe_no_move|{pre_note}", vals_center, vals_center)

    # step = 0 é usado por HOLD / SAT_HOLD: apenas leitura, sem testar ±passo.
    if step_deg <= 1e-12:
        return _cycle_result(J_center, J_center, 0.0, pre_note, vals_center, vals_center)

    p_center = float(pos_cmd[ch])

    if adaptive_stepper is not None:
        step_list = adaptive_stepper.multiscale_steps_for(ch, J_center, step_deg)
    else:
        step_list = [step_deg]

    multi_candidates = [(J_center, p_center, 0, " center", 0.0)]
    vals_at = {round(p_center, 9): vals_center}

    for local_step in step_list:
        local_step = abs(float(local_step))
        if local_step <= 1e-12:
            continue

        p_plus = max(args.bounds_min, min(args.bounds_max, p_center + local_step))
        p_minus = max(args.bounds_min, min(args.bounds_max, p_center - local_step))

        # +passo
        if abs(p_plus - pos_cmd[ch]) > 1e-12:
            move_and_wait(mpc, pos_cmd, ch, p_plus, args)
            J_plus, vals_plus = measure()
        else:
            J_plus, vals_plus = J_center, vals_center
        if J_plus is not None:
            multi_candidates.append((J_plus, p_plus, +1, f" +{local_step:.4f}", local_step))
            vals_at[round(p_plus, 9)] = vals_plus

        # -passo
        if abs(p_minus - pos_cmd[ch]) > 1e-12:
            move_and_wait(mpc, pos_cmd, ch, p_minus, args)
            J_minus, vals_minus = measure()
        else:
            J_minus, vals_minus = J_center, vals_center
        if J_minus is not None:
            multi_candidates.append((J_minus, p_minus, -1, f" -{local_step:.4f}", local_step))
            vals_at[round(p_minus, 9)] = vals_minus

        # Se algum ponto já atingiu a saturação, não perturba mais o topo.
        if adaptive_stepper is not None:
            finite_J = [c[0] for c in multi_candidates if _isfinite(c[0])]
            if finite_J and max(finite_J) >= adaptive_stepper.saturation_J:
                break

        # Volta ao centro antes da próxima escala, para um teste não contaminar o outro.
        if abs(pos_cmd[ch] - p_center) > 1e-12:
            move_and_wait(mpc, pos_cmd, ch, p_center, args)

    if adaptive_stepper is not None:
        best_J, best_pos, best_action = adaptive_stepper.decide_from_candidates(
            ch=ch, J_center=J_center, p_center=p_center,
            candidates=multi_candidates, scheduled_step_deg=base_step_deg,
        )
        best_action = f"{best_action}|steps={','.join(f'{x:.3f}' for x in step_list)}|{pre_note}"
    else:
        valid = [(J, pos, label) for (J, pos, _d, label, _s) in multi_candidates if J is not None]
        best_J, best_pos, best_label = max(valid, key=lambda item: item[0])
        best_action = f"CH{ch}{best_label}|{pre_note}"

    if abs(pos_cmd[ch] - best_pos) > 1e-12:
        move_and_wait(mpc, pos_cmd, ch, best_pos, args)

    vals_best = vals_at.get(round(float(best_pos), 9), vals_center)
    return _cycle_result(J_center, best_J, step_deg, best_action, vals_center, vals_best)


def optimize_paddle_simple(mpc, pos_cmd, measure, ch, args):
    """
    Controlador SIMPLES: mede o centro, testa +passo e -passo e vai para a
    posição de maior J. O passo depende só de J (step_from_score); não há
    memória entre ciclos nem travas de HOLD.
    """
    J0, vals0 = measure()
    if J0 is None:
        return _cycle_result(None, None, 0.0, f"CH{ch} no_data", vals0, vals0)

    step_deg = step_from_score(J0, args.step_large_deg, args.step_medium_deg,
                               args.step_small_deg, args.step_fine_deg)

    p0 = float(pos_cmd[ch])
    best_J, best_pos, best_action, best_vals = J0, p0, f"CH{ch} center", vals0

    for candidate, label in ((p0 + step_deg, "+"), (p0 - step_deg, "-")):
        candidate = max(args.bounds_min, min(args.bounds_max, candidate))
        if abs(candidate - p0) <= 1e-12:
            continue
        if not move_and_wait(mpc, pos_cmd, ch, candidate, args):
            continue
        J_c, vals_c = measure()
        if J_c is not None and (not _isfinite(best_J) or J_c > best_J):
            best_J, best_pos, best_action, best_vals = J_c, candidate, f"CH{ch}{label}", vals_c

    if abs(best_pos - pos_cmd[ch]) > 1e-12:
        move_and_wait(mpc, pos_cmd, ch, best_pos, args)

    return _cycle_result(J0, best_J, step_deg, best_action, vals0, best_vals)


def control_thread_func(state: SharedState, mpc, args, adaptive_stepper):
    """Thread de controle: única que comanda o MPC320. Otimiza um paddle por ciclo."""
    order = list(args.paddles)
    period = 1.0 / args.control_hz if args.control_hz and args.control_hz > 0 else 0.0
    basis = state.control_basis
    w = state.opposite_error_weight

    def measure():
        return measure_J_shared(state, basis, w, args.navg, args.measure_timeout_s)

    k = 0
    t_last = -1e9
    while state.running:
        now = time.perf_counter()
        if period > 0 and (now - t_last) < period:
            time.sleep(min(0.002, period - (now - t_last)))
            continue
        t_last = now

        ch = order[k % len(order)]
        k += 1

        with state.lock:
            raw = dict(state.raw_vals)
        if not raw:
            time.sleep(0.005)
            continue

        signal_ok, signal_den, signal_label = signal_status_from_vals(raw, basis, args.signal_sum_min)

        try:
            if args.controller == "adaptativo":
                res = optimize_paddle_adaptive(mpc, state.pos_cmd, measure, ch, args,
                                               adaptive_stepper, safe_no_move=not signal_ok)
            elif signal_ok:
                res = optimize_paddle_simple(mpc, state.pos_cmd, measure, ch, args)
            else:
                res = _cycle_result(None, None, 0.0, f"CH{ch}_safe_no_move", raw, raw)
        except Exception as exc:
            res = _cycle_result(None, None, 0.0, f"CH{ch}_erro:{type(exc).__name__}:{exc}", raw, raw)
            time.sleep(0.05)

        action = res["acao"]
        if not signal_ok:
            action = f"{action}|signal_{signal_label}={signal_den:.6f}<min{args.signal_sum_min:.6f}"

        with state.lock:
            if res["J_depois"] is not None:
                state.J_ctrl = res["J_depois"]
            state.last_step = res["passo"]
            state.last_action = action
            state.last_paddle = ch
            t_rel = state.t_rel
            sample_idx = state.sample_idx
            pos_after = dict(state.pos_cmd)
            ctrl_logger = state.ctrl_logger

        if ctrl_logger is not None:
            st0 = compute_stokes_from_vals(res["vals_antes"])
            st1 = compute_stokes_from_vals(res["vals_depois"])
            ctrl_logger.append([
                f"{t_rel:.6f}", sample_idx, ch, args.controller, basis,
                _fmt(res["J_antes"]), _fmt(res["J_depois"]), _fmt(res["passo"]),
                _fmt(st0["s1"]), _fmt(st0["s2"]), _fmt(st1["s1"]), _fmt(st1["s2"]),
                f"{pos_after[1]:.6f}", f"{pos_after[2]:.6f}", f"{pos_after[3]:.6f}",
                action,
            ])

        if args.control_sleep_s > 0:
            time.sleep(args.control_sleep_s)


# -----------------------------------------------------------------------------
# Funções auxiliares de arquivos e de parsing
# -----------------------------------------------------------------------------
def _pad_min_csv_path(save_dir: str) -> str:
    return os.path.join(save_dir, "pad_min.csv")


def _save_pad_min_csv(save_dir: str, impacts: dict[int, float], pad_min: list[int]):
    os.makedirs(save_dir, exist_ok=True)
    p = _pad_min_csv_path(save_dir)
    with open(p, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["rank", "paddle", "impact"])
        for rank, pad in enumerate(pad_min, start=1):
            w.writerow([rank, pad, f"{impacts.get(pad, 0.0):.12g}"])
    return p


def _load_pad_min(save_dir: str):
    p = _pad_min_csv_path(save_dir)
    if not os.path.exists(p):
        return None
    try:
        pads = []
        with open(p, "r", encoding="utf-8") as f:
            r = csv.DictReader(f)
            for row in r:
                pads.append(int(row["paddle"]))
        return pads or None
    except Exception:
        return None



def parse_float_csv_list(csv_str: str):
    """
    Converte uma string tipo "1.0,0.40,0.15,0.05" em lista de floats.
    Aceita vírgula, ponto e vírgula ou espaços como separadores.
    Se vier vazio ou inválido, retorna a lista padrão para a busca multiescala.
    """
    default = [1.0, 0.40, 0.15, 0.05]
    if csv_str is None:
        return default

    txt = str(csv_str).strip()
    if not txt:
        return default

    # Permite separadores comuns: vírgula, ponto e vírgula e espaço.
    for sep in [";", " ", "\t", "\n"]:
        txt = txt.replace(sep, ",")

    vals = []
    for part in txt.split(","):
        part = part.strip()
        if not part:
            continue
        try:
            val = abs(float(part))
            if val > 1e-12:
                vals.append(val)
        except Exception:
            pass

    return vals or default

def parse_paddle_order(order_str: str):
    """
    Converte "1,3,2" em [1, 3, 2].
    """
    try:
        pads = [int(x.strip()) for x in str(order_str).split(",") if x.strip()]
    except Exception:
        pads = [1, 3, 2]
    pads = [p for p in pads if p in (1, 2, 3)]
    # remove duplicatas preservando ordem
    out = []
    for p in pads:
        if p not in out:
            out.append(p)
    return out or [1, 3, 2]


def parse_paddle_step_scale(scale_str: str):
    """
    Converte "1:1.0,2:0.6,3:0.7" em {1:1.0, 2:0.6, 3:0.7}.
    """
    out = {}
    if not scale_str:
        return out
    for part in str(scale_str).split(","):
        part = part.strip()
        if not part:
            continue
        try:
            k, v = part.split(":")
            k = int(k.strip())
            v = float(v.strip())
            if k in (1, 2, 3) and v > 0:
                out[k] = v
        except Exception:
            pass
    return out


# -----------------------------------------------------------------------------
# Subcomando: serie
# -----------------------------------------------------------------------------
def build_stepper_from_args(args):
    if args.controller != "adaptativo" or args.disable_adaptive_steps:
        return None
    return TopAwareStepController(
        min_step_deg=args.step_min_deg,
        max_step_deg=args.step_max_deg,
        shrink_factor=args.step_shrink_factor,
        grow_factor=args.step_grow_factor,
        improve_tol_J=args.improve_tol_J,
        reverse_shrink_factor=args.reverse_shrink_factor,
        near_top_J=args.near_top_J,
        near_top_grow_factor=args.near_top_grow_factor,
        hold_enable=not args.disable_hold,
        hold_count_limit=args.hold_count_limit,
        hold_drop_J=args.hold_drop_J,
        reacquire_step_deg=args.reacquire_step_deg,
        hold_min_J=args.hold_min_J,
        escape_step_deg=args.escape_step_deg,
        fine_mode_J=args.fine_mode_J,
        not_top_floor_deg=args.not_top_floor_deg,
        paddle_step_scale=parse_paddle_step_scale(args.paddle_step_scale),
        saturation_lock_enable=not args.disable_saturation_lock,
        saturation_eff=args.saturation_eff,
        saturation_release_drop_J=args.saturation_release_drop_J,
        saturation_reacquire_step_deg=args.saturation_reacquire_step_deg,
        multiscale_enable=not args.disable_multiscale,
        multiscale_start_J=args.multiscale_start_J,
        multiscale_steps=parse_float_csv_list(args.multiscale_steps),
    )


def make_loggers(args, with_controller: bool):
    ts = BufferedCsvLogger(
        save_dir=args.save_dir, prefix=_file_prefix("timeseries", args.place),
        header=TIMESERIES_HEADER,
        flush_every_rows=args.flush_every_rows, flush_every_s=args.flush_every_s,
    ).start()
    ctrl = None
    if with_controller:
        ctrl = BufferedCsvLogger(
            save_dir=args.save_dir, prefix=_file_prefix("controller", args.place),
            header=CONTROLLER_HEADER,
            flush_every_rows=args.flush_every_rows, flush_every_s=args.flush_every_s,
        ).start()
    return ts, ctrl


def cmd_serie(args):
    ads_list, f_list, mapping = init_ads_from_args(args)

    state = SharedState()
    ctx = None
    mpc = None
    velocity_applied = None
    adaptive_stepper = None

    if args.optimize:
        state.control_basis = args.control_basis if args.control_basis is not None else minimize_to_control_basis(args.minimize)
        state.opposite_error_weight = float(args.opposite_error_weight)
        ctx, mpc, _, velocity_applied = mpc_open(args.serial_mpc, velocity=args.mpc_velocity)
        for ch in (1, 2, 3):
            sent = safe_move_abs(mpc, ch, state.pos_cmd[ch], args.bounds_min, args.bounds_max,
                                 io_delay_s=args.usb_io_delay_s)
            if sent is not None:
                state.pos_cmd[ch] = sent
        if args.settle_s > 0:
            time.sleep(args.settle_s)
        adaptive_stepper = build_stepper_from_args(args)
    elif args.control_basis is not None or args.minimize:
        # Sem controle, J_inst ainda é calculado e gravado para referência.
        state.control_basis = args.control_basis if args.control_basis is not None else minimize_to_control_basis(args.minimize)
        state.opposite_error_weight = float(args.opposite_error_weight)

    ts_logger = None
    ctrl_logger = None
    saving = (args.save_mode == "on")
    if saving:
        ts_logger, ctrl_logger = make_loggers(args, args.optimize)
        state.ts_logger, state.ctrl_logger = ts_logger, ctrl_logger
        print(f"Série temporal -> {ts_logger.filepath}")
        if ctrl_logger is not None:
            print(f"Registro do controle -> {ctrl_logger.filepath}")
    elif args.save_mode == "toggle":
        print("Modo ALTERNAR: tecla 's' liga/desliga o salvamento; 'q' sai.")
    else:
        print("Modo SOMENTE LEITURA (sem CSV).")

    print(f"I2C barramento {args.bus} | endereços {[hex(a) for a in args.addr]} | ganho {args.gain} V | taxa_idx {args.datarate_idx}")
    print(f"Detectores: {', '.join([n.upper() for n, _, _ in mapping])}")
    if args.optimize:
        step_mode = "adaptativo" if adaptive_stepper is not None else "por faixas de J"
        settle_v_info = args.settle_velocity_deg_s if args.settle_velocity_deg_s is not None else float(args.mpc_velocity)
        print(
            f"[MPC] controle LIGADO | controlador={args.controller} ({step_mode}) | base={state.control_basis} | "
            f"peso_erro_oposto={args.opposite_error_weight} | paddles={args.paddles} | n_medias={args.navg} | "
            f"velocidade_solicitada={args.mpc_velocity} | velocidade_aplicada={velocity_applied} | "
            f"modo_espera={args.settle_mode} | espera_min={args.settle_s} s | v_espera={settle_v_info} graus/s"
        )
    print("-" * 110)

    t0 = time.perf_counter()
    t_acq = threading.Thread(target=acquisition_thread_func,
                             args=(state, ads_list, f_list, mapping, args, t0), daemon=True)
    t_acq.start()

    t_ctrl = None
    if args.optimize:
        t_ctrl = threading.Thread(target=control_thread_func,
                                  args=(state, mpc, args, adaptive_stepper), daemon=True)
        t_ctrl.start()

    def maybe_toggle(key):
        nonlocal saving, ts_logger, ctrl_logger
        if args.save_mode != "toggle" or key is None:
            return False
        if key.lower() == "q":
            return True
        if key.lower() == "s":
            saving = not saving
            if saving:
                ts_logger, ctrl_logger = make_loggers(args, args.optimize)
                with state.lock:
                    state.ts_logger, state.ctrl_logger = ts_logger, ctrl_logger
                print(f"\n[SALVAMENTO LIGADO] Série temporal -> {ts_logger.filepath}")
                if ctrl_logger is not None:
                    print(f"[SALVAMENTO LIGADO] Controle -> {ctrl_logger.filepath}")
            else:
                with state.lock:
                    state.ts_logger, state.ctrl_logger = None, None
                for lg in (ts_logger, ctrl_logger):
                    if lg is not None:
                        lg.close()
                print("\n[SALVAMENTO DESLIGADO] (arquivos fechados)")
        return False

    poller = None
    t_last_print = -1e9
    try:
        poller = KeyPoller() if args.save_mode == "toggle" else None
        if poller:
            poller.__enter__()

        while (time.perf_counter() - t0) < args.duration:
            if poller and maybe_toggle(poller.poll()):
                break

            snap = state.snapshot()
            st = snap["stokes"]
            if not st:
                time.sleep(0.005)
                continue

            t_rel = snap["t_rel"]
            if args.print_every_s <= 0 or (t_rel - t_last_print) >= args.print_every_s:
                t_last_print = t_rel
                msg = (
                    f"{t_rel:8.3f}s | "
                    f"S=[1, {st['s1']:+.6f}, {st['s2']:+.6f}]  "
                    f"Hn:{st['h_norm']: .6f}  Vn:{st['v_norm']: .6f}  "
                    f"Dn:{st['d_norm']: .6f}  An:{st['a_norm']: .6f}  "
                    f"HVsum:{st['hv_sum']: .6f}V  DAsum:{st['da_sum']: .6f}V  "
                    f"fs~{snap['sample_rate_hz']:.1f} Hz"
                )
                if args.optimize:
                    pos_cmd = snap["pos_cmd"]
                    details = control_metric_details(snap["raw_vals"], state.control_basis,
                                                      opposite_error_weight=args.opposite_error_weight)
                    msg += (
                        f" | J={snap['J_ctrl']:+.6f}"
                        f" J_inst={snap['J_inst']:+.6f}"
                        f" J_alvo={details['target_score']:+.6f}"
                        f" erro_{details['opposite_label']}={details['opposite_error']:.6f}"
                        f" cmd=({pos_cmd[1]:.2f},{pos_cmd[2]:.2f},{pos_cmd[3]:.2f})"
                        f" passo={snap['last_step']:.3f}"
                        f" acao={snap['last_action']}"
                    )
                if saving:
                    msg += " [SAVE]"
                print(msg)

            time.sleep(0.002)

    except KeyboardInterrupt:
        print("\nInterrupção detectada (Ctrl+C).")
    finally:
        state.running = False
        if poller:
            poller.__exit__(None, None, None)
        t_acq.join(timeout=2.0)
        if t_ctrl is not None:
            t_ctrl.join(timeout=5.0)
        with state.lock:
            state.ts_logger, state.ctrl_logger = None, None
        for lg in (ts_logger, ctrl_logger):
            if lg is not None:
                lg.close()
        if args.optimize:
            mpc_close(ctx, mpc)

    if ts_logger is not None and ts_logger.filepath:
        print(f"\nSérie temporal salva em: {ts_logger.filepath}")
    if ctrl_logger is not None and ctrl_logger.filepath:
        print(f"Registro do controle salvo em: {ctrl_logger.filepath}")


# -----------------------------------------------------------------------------
# Subcomandos: varredura e varredura_geral
# -----------------------------------------------------------------------------
def cmd_varredura(args):
    """
    Varre cada paddle de 0 a 160 graus (os outros ficam em 0) e mede uma
    métrica: um detector (h, v, d, a, l, r) ou um parâmetro de Stokes (s1, s2).
    O impacto de cada paddle é o desvio padrão da métrica ao longo da varredura.
    """
    ads_list, f_list, mapping = init_ads_from_args(args)

    base = args.base.lower()
    valid = [n for n, _, _ in mapping] + ["s1", "s2"]
    if base not in valid:
        raise ValueError(f"detector '{base}' não existe. Use um de {valid}")

    ctx, mpc, _, velocity_applied = mpc_open(args.serial_mpc, velocity=args.mpc_velocity)
    try:
        home_pos_blind(mpc, io_delay_s=args.usb_io_delay_s)
        time.sleep(max(0.5, args.settle_s))

        names = [name for name, _, _ in mapping]
        scan_rows = []
        series = {1: [], 2: [], 3: []}
        print(f"[MPC] velocidade_aplicada={velocity_applied}")

        for paddle in (1, 2, 3):
            for pos in range(0, 161, args.step):
                safe_move_abs(mpc, paddle, pos, 0.0, 160.0, io_delay_s=args.usb_io_delay_s)
                time.sleep(args.settle_s)
                vals = dict(zip(names, safe_read_all(ads_list, f_list, mapping, io_delay_s=args.ads_io_delay_s)))
                st = compute_stokes_from_vals(vals)
                metric = st[base] if base in ("s1", "s2") else vals.get(base, float("nan"))
                series[paddle].append(metric)
                scan_rows.append((paddle, pos, st, metric))
                print(
                    f"Paddle {paddle} - {pos:3d}° -> {base.upper()}={metric:.6f} | "
                    f"H={st['h']:.6f} V={st['v']:.6f} D={st['d']:.6f} A={st['a']:.6f} "
                    f"S1={st['s1']:+.6f} S2={st['s2']:+.6f}"
                )

        impacts = {}
        for paddle, ys in series.items():
            ok = [y for y in ys if _isfinite(y)]
            impacts[paddle] = statistics.stdev(ok) if len(ok) >= 2 else 0.0
            print(f"Impacto do paddle {paddle}: {impacts[paddle]:.6f}")

        pad_min = [pad for pad, _ in sorted(impacts.items(), key=lambda kv: kv[1], reverse=True)]
        print(f"\npad_min (ordem de impacto em {base.upper()}): {pad_min}")

        if args.save_csv:
            path = _save_pad_min_csv(args.save_dir, impacts, pad_min)
            print(f"pad_min salvo em: {path}")

        if args.save_scan_csv:
            os.makedirs(args.save_dir, exist_ok=True)
            ts = datetime.now().strftime("%d-%m-%Y_%H-%M-%S")
            scan_path = os.path.join(args.save_dir, f"power_scan_{base}_{ts}.csv")
            with open(scan_path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["paddle", "position_deg", "ten_h", "ten_v", "ten_d", "ten_a", "S1n", "S2n", f"metric_{base}"])
                for paddle, pos, st, metric in scan_rows:
                    w.writerow([paddle, pos,
                                f"{st['h']:.12g}", f"{st['v']:.12g}", f"{st['d']:.12g}", f"{st['a']:.12g}",
                                f"{st['s1']:.12g}", f"{st['s2']:.12g}", f"{metric:.12g}"])
            print(f"Varredura salva em: {scan_path}")
    finally:
        mpc_close(ctx, mpc)


def cmd_varredura_geral(args):
    """
    Varre os 3 paddles (ida 0->160 e, opcionalmente, volta 160->0), medindo
    H, V, D, A, S1 e S2 em cada posição. Mostra o impacto (desvio padrão) por
    canal, o impacto combinado dos 4 detectores, a ordem dos paddles e a
    posição do máximo de cada canal.
    """
    ads_list, f_list, mapping = init_ads_from_args(args)
    names = [name for name, _, _ in mapping]
    ctx, mpc, _, velocity_applied = mpc_open(args.serial_mpc, velocity=args.mpc_velocity)

    pads = (1, 2, 3)
    channels = ["ten_h", "ten_v", "ten_d", "ten_a", "S1", "S2"]
    st_key = {"ten_h": "h", "ten_v": "v", "ten_d": "d", "ten_a": "a", "S1": "s1", "S2": "s2"}
    positions = {pad: [] for pad in pads}
    series = {ch: {pad: [] for pad in pads} for ch in channels}

    forward = list(range(0, 161, args.step))
    backward = list(range(160, -1, -args.step)) if not args.no_back_sweep else []

    try:
        print(f"[MPC] velocidade_aplicada={velocity_applied}")
        home_pos_blind(mpc, io_delay_s=args.usb_io_delay_s)
        time.sleep(max(0.5, args.settle_s))

        for pad in pads:
            for _ in range(max(1, args.cycles)):
                for direction, scan in (("ida", forward), ("volta", backward)):
                    for pos in scan:
                        safe_move_abs(mpc, pad, pos, 0.0, 160.0, io_delay_s=args.usb_io_delay_s)
                        time.sleep(args.settle_s)
                        vals = dict(zip(names, safe_read_all(ads_list, f_list, mapping, io_delay_s=args.ads_io_delay_s)))
                        st = compute_stokes_from_vals(vals)
                        positions[pad].append(pos)
                        for ch in channels:
                            series[ch][pad].append(st[st_key[ch]])
                        print(
                            f"Paddle {pad} | {direction:5s} | {pos:3d}° -> "
                            f"H:{st['h']:.6e} V:{st['v']:.6e} D:{st['d']:.6e} A:{st['a']:.6e} "
                            f"S1:{st['s1']:+.6f} S2:{st['s2']:+.6f}"
                        )

        impacts = {ch: {} for ch in channels}
        combined = {}
        maxima = {ch: {} for ch in channels}
        for pad in pads:
            total = 0.0
            for ch in channels:
                pts = [(p, y) for p, y in zip(positions[pad], series[ch][pad]) if _isfinite(y)]
                ys = [y for _, y in pts]
                sd = statistics.stdev(ys) if len(ys) >= 2 else 0.0
                impacts[ch][pad] = sd
                if ch.startswith("ten_"):
                    total += sd
                maxima[ch][pad] = max(pts, key=lambda py: py[1]) if pts else (float("nan"), float("nan"))
            combined[pad] = total
        pad_order = [p for p, _ in sorted(combined.items(), key=lambda kv: kv[1], reverse=True)]

        print("\nImpacto por canal (desvio padrão):")
        for ch in channels:
            print(f"  {ch}: " + ", ".join(f"paddle {pad}={impacts[ch][pad]:.6e}" for pad in pads))
        print("Impacto combinado (H+V+D+A):")
        print("  " + ", ".join(f"paddle {pad}={combined[pad]:.6e}" for pad in pads))
        print(f"Ordem dos paddles: {pad_order}")
        print("Posição do máximo de cada canal:")
        for ch in channels:
            print(f"  {ch}: " + ", ".join(
                f"paddle {pad}={maxima[ch][pad][0]}° ({maxima[ch][pad][1]:.6g})" for pad in pads))

        if args.save_csv:
            os.makedirs(args.save_dir, exist_ok=True)
            ts = datetime.now().strftime("%d-%m-%Y_%H-%M-%S")
            csv_path = os.path.join(args.save_dir, f"{_file_prefix('power_impact_geral', args.place)}_{ts}.csv")
            with open(csv_path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["paddle", "position_deg", "ten_h", "ten_v", "ten_d", "ten_a", "S1n", "S2n"])
                for pad in pads:
                    for i, pos in enumerate(positions[pad]):
                        w.writerow([pad, pos] + [f"{series[ch][pad][i]:.6e}" for ch in channels])
            print(f"Varredura salva em: {csv_path}")
    finally:
        mpc_close(ctx, mpc)


# -----------------------------------------------------------------------------
# Subcomandos: mover e compensacao
# -----------------------------------------------------------------------------
def cmd_move(args):
    ctx, mpc, _, velocity_applied = mpc_open(args.serial_mpc, velocity=args.mpc_velocity)
    try:
        safe_move_abs(mpc, args.paddle, float(args.pos), 0.0, 170.0, io_delay_s=args.usb_io_delay_s)
        time.sleep(args.settle_s)
        print(f"Paddle {args.paddle} -> comando enviado para {float(args.pos):.2f} graus | velocidade_aplicada={velocity_applied}")
    finally:
        mpc_close(ctx, mpc)


def cmd_compensation(args):
    gain_map = {
        "6.144": ADS1x15.ADS1115.PGA_6_144V,
        "4.096": ADS1x15.ADS1115.PGA_4_096V,
        "2.048": ADS1x15.ADS1115.PGA_2_048V,
        "1.024": ADS1x15.ADS1115.PGA_1_024V,
        "0.512": ADS1x15.ADS1115.PGA_0_512V,
        "0.256": ADS1x15.ADS1115.PGA_0_256V,
    }

    ads_list, f_list = init_ads_modules(args.bus, args.addr, gain_map[args.gain], args.datarate_idx)
    mapping = build_default_mapping(len(ads_list))

    base = args.base.lower()
    if base not in [n for n, _, _ in mapping]:
        raise ValueError(f"base '{base}' não existe.")

    ctx, mpc, _, velocity_applied = mpc_open(args.serial_mpc, velocity=args.mpc_velocity)

    pad_min = _load_pad_min(args.save_dir)
    if not pad_min:
        pad_min = [1, 2, 3]

    pos_cmd = {1: 80.0, 2: 80.0, 3: 80.0}

    try:
        move_def_blind(mpc, io_delay_s=args.usb_io_delay_s)
        time.sleep(0.5)

        t0 = time.perf_counter()
        direction_sign = {1: +1.0, 2: +1.0, 3: +1.0}

        print(f"[compensacao] limiar={args.threshold:.6f} V | detector={base.upper()} | pad_min={pad_min} | velocidade_aplicada={velocity_applied}")

        while True:
            P_a = safe_read_one(ads_list, f_list, mapping, base, io_delay_s=args.ads_io_delay_s)
            t = time.perf_counter() - t0

            try:
                diff = abs(args.threshold - P_a)
            except Exception:
                diff = float("nan")

            if diff == diff:
                if diff > 0.2:
                    step_size = 10.0
                elif diff > 0.1:
                    step_size = 5.0
                elif diff > 0.05:
                    step_size = 3.0
                else:
                    step_size = 2.0
            else:
                step_size = 2.0

            print(f"{t:8.2f}s | {base.upper()}={P_a:.6f} V | diff={diff:.6f} | step={step_size}")

            if P_a == P_a and P_a > args.threshold:
                for pad in pad_min:
                    delta = direction_sign[pad] * step_size
                    new_pos = pos_cmd[pad] + delta

                    if new_pos >= args.bounds_max:
                        new_pos = args.bounds_max
                        direction_sign[pad] = -1.0
                    elif new_pos <= args.bounds_min:
                        new_pos = args.bounds_min
                        direction_sign[pad] = +1.0

                    sent = safe_move_abs(mpc, pad, new_pos, args.bounds_min, args.bounds_max,
                                         io_delay_s=args.usb_io_delay_s)
                    if sent is not None:
                        pos_cmd[pad] = sent

                    time.sleep(args.settle_s)
            else:
                time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nInterrupção detectada.")
    finally:
        mpc_close(ctx, mpc)


# -----------------------------------------------------------------------------
# Linha de comando
# -----------------------------------------------------------------------------
def build_parser():
    p = argparse.ArgumentParser(
        prog="pola_control.py",
        description="Controle de polarização com Raspberry Pi + ADS1115 + Thorlabs MPC320.",
    )
    sub = p.add_subparsers(dest="cmd", required=True, metavar="subcomando")

    def add_ads_opts(pp):
        g = pp.add_argument_group("ADS1115 (leitura dos detectores)")
        g.add_argument("--barramento", dest="bus", type=int, default=1,
                       help="Barramento I2C (padrão: 1).")
        g.add_argument("--endereco", dest="addr", type=lambda x: int(x, 0), action="append", default=None,
                       help="Endereço I2C do ADS1115 (padrão: 0x48). Repita para usar 2 ADS.")
        g.add_argument("--ganho", dest="gain", type=str, default="4.096",
                       choices=["6.144", "4.096", "2.048", "1.024", "0.512", "0.256"],
                       help="Fundo de escala do ADS1115 em volts (padrão: 4.096).")
        g.add_argument("--taxa_idx", dest="datarate_idx", type=int, default=7,
                       help="Índice da taxa de amostragem do ADS1115, 0..7 (padrão: 7).")
        g.add_argument("--atraso_ads_s", dest="ads_io_delay_s", type=float, default=None,
                       help="Pausa após cada leitura de canal do ADS, em s.")

    def add_mpc_opts(pp):
        g = pp.add_argument_group("MPC320 (controlador de polarização)")
        g.add_argument("--porta_mpc", dest="serial_mpc", type=str, default=None,
                       help="Porta serial do MPC320 (padrão: detecção automática ou /dev/ttyUSB0).")
        g.add_argument("--velocidade_mpc", dest="mpc_velocity", type=int, default=150,
                       help="Velocidade solicitada ao MPC320; se rejeitada, usa 100 (padrão: 150).")
        g.add_argument("--atraso_usb_s", dest="usb_io_delay_s", type=float, default=0.002,
                       help="Pausa entre comandos USB ao MPC, em s (padrão: 0.002).")

    # ------------------------------------------------------------------ serie
    a = sub.add_parser("serie", help="Série temporal (H, V, D, A, S1, S2) + controle opcional.")
    add_ads_opts(a)
    add_mpc_opts(a)

    g = a.add_argument_group("Execução e salvamento")
    g.add_argument("--duracao", dest="duration", type=float, default=60.0,
                   help="Duração total da execução, em s (padrão: 60).")
    g.add_argument("--pasta", dest="save_dir", type=str, default=DEFAULT_SAVE_DIR,
                   help=f"Pasta onde os CSV são salvos (padrão: {DEFAULT_SAVE_DIR}).")
    g.add_argument("--local", dest="place", type=str, default="",
                   help="Rótulo opcional incluído no nome dos arquivos (ex.: EQL-CTG-PBS).")
    g.add_argument("--salvar", dest="save_mode", choices=["sim", "nao", "alternar"], default="sim",
                   help="sim: salva CSV; nao: só leitura; alternar: tecla 's' liga/desliga e 'q' sai.")
    g.add_argument("--imprimir_cada_s", dest="print_every_s", type=float, default=None,
                   help="Intervalo entre linhas impressas no terminal, em s.")
    g.add_argument("--gravar_cada_linhas", dest="flush_every_rows", type=int, default=200,
                   help="Grava o buffer no disco a cada N linhas (padrão: 200).")
    g.add_argument("--gravar_cada_s", dest="flush_every_s", type=float, default=10.0,
                   help="Grava o buffer no disco no máximo a cada N s (padrão: 10).")
    g.add_argument("--pausa_aquisicao_s", dest="acq_sleep_s", type=float, default=0.0,
                   help="Pausa extra entre amostras na thread de aquisição, em s (padrão: 0).")

    g = a.add_argument_group("Controle")
    g.add_argument("--otimizar", dest="optimize", action="store_true",
                   help="Liga o controle automático dos paddles.")
    g.add_argument("--controlador", dest="controller", choices=["adaptativo", "simples"], default="adaptativo",
                   help="adaptativo: passo adaptativo, multiescala e travas HOLD/SAT_HOLD; "
                        "simples: passo só por faixas de J (padrão: adaptativo).")
    g.add_argument("--minimizar", dest="minimize", choices=["h", "v", "d", "a"], default="h",
                   help="Canal a minimizar quando --base_controle não é dada "
                        "(h -> HV_VMAX, v -> HV_HMAX, d -> DA_AMAX, a -> DA_DMAX).")
    g.add_argument("--base_controle", dest="control_basis",
                   choices=["HV_VMAX", "HV_HMAX", "DA_DMAX", "DA_AMAX"], default=None,
                   help="Base de controle explícita; tem prioridade sobre --minimizar.")
    g.add_argument("--peso_erro_oposto", dest="opposite_error_weight", type=float, default=None,
                   help="Peso w da penalização da base oposta (HV penaliza D!=A; DA penaliza H!=V). "
                        "Padrão: 0.25 no adaptativo, 0 no simples.")
    g.add_argument("--paddles", dest="paddle_order", type=str, default=None,
                   help="Paddles que atuam, na ordem de visita, ex.: 1,3,2 ou 1,3. "
                        "Padrão: 1,3,2 no adaptativo, 1,2,3 no simples.")
    g.add_argument("--n_medias", dest="navg", type=int, default=None,
                   help="Amostras novas promediadas em cada medida de J. Padrão: 10 no adaptativo, 2 no simples.")
    g.add_argument("--timeout_medida_s", dest="measure_timeout_s", type=float, default=0.2,
                   help="Tempo máximo de espera por cada amostra nova, em s (padrão: 0.2).")
    g.add_argument("--freq_controle", dest="control_hz", type=float, default=None,
                   help="Frequência máxima de ciclos de controle, em Hz; 0 = sem limite. "
                        "Padrão: 20 no adaptativo, 0 no simples.")
    g.add_argument("--pausa_controle_s", dest="control_sleep_s", type=float, default=0.0,
                   help="Pausa extra após cada ciclo de controle, em s (padrão: 0).")
    g.add_argument("--sinal_minimo", dest="signal_sum_min", type=float, default=0.02,
                   help="Soma mínima da base ativa (H+V ou D+A), em V, para permitir movimento (padrão: 0.02).")

    g = a.add_argument_group("Movimento e espera do MPC")
    g.add_argument("--espera_s", dest="settle_s", type=float, default=0.02,
                   help="Modo fixo: espera após cada movimento. Modo auto: espera mínima (padrão: 0.02 s).")
    g.add_argument("--modo_espera", dest="settle_mode", choices=["auto", "fixo"], default=None,
                   help="auto: max(espera_s, delta/velocidade + extra); fixo: só espera_s. "
                        "Padrão: auto no adaptativo, fixo no simples.")
    g.add_argument("--velocidade_espera_graus_s", dest="settle_velocity_deg_s", type=float, default=None,
                   help="Velocidade efetiva do paddle em graus/s para o modo auto (padrão: --velocidade_mpc).")
    g.add_argument("--espera_extra_s", dest="settle_overhead_s", type=float, default=0.05,
                   help="Tempo extra somado no modo auto, em s (padrão: 0.05).")
    g.add_argument("--espera_max_s", dest="settle_max_s", type=float, default=2.0,
                   help="Teto da espera no modo auto, em s; 0 = sem teto (padrão: 2).")
    g.add_argument("--limite_min", dest="bounds_min", type=float, default=0.0,
                   help="Posição mínima permitida dos paddles, em graus (padrão: 0).")
    g.add_argument("--limite_max", dest="bounds_max", type=float, default=170.0,
                   help="Posição máxima permitida dos paddles, em graus (padrão: 170).")

    g = a.add_argument_group("Passos por faixa de J (usados pelos dois controladores)")
    g.add_argument("--passo_grande", dest="step_large_deg", type=float, default=12.0,
                   help="Passo longe do topo, em graus (padrão: 12).")
    g.add_argument("--passo_medio", dest="step_medium_deg", type=float, default=6.0,
                   help="Passo intermediário (padrão: 6).")
    g.add_argument("--passo_pequeno", dest="step_small_deg", type=float, default=2.0,
                   help="Passo perto do topo (padrão: 2).")
    g.add_argument("--passo_fino", dest="step_fine_deg", type=float, default=None,
                   help="Passo no topo. Padrão: 0.30 no adaptativo, 0.8 no simples.")

    g = a.add_argument_group("Controlador adaptativo: passo")
    g.add_argument("--sem_passo_adaptativo", dest="disable_adaptive_steps", action="store_true",
                   help="Desliga a adaptação e usa só os passos por faixa de J.")
    g.add_argument("--passo_min", dest="step_min_deg", type=float, default=0.05,
                   help="Menor passo permitido, em graus (padrão: 0.05).")
    g.add_argument("--passo_max", dest="step_max_deg", type=float, default=14.0,
                   help="Maior passo permitido, em graus (padrão: 14).")
    g.add_argument("--fator_reducao", dest="step_shrink_factor", type=float, default=0.55,
                   help="Fator de redução quando o centro vence ou a melhora é pequena (padrão: 0.55).")
    g.add_argument("--fator_crescimento", dest="step_grow_factor", type=float, default=1.35,
                   help="Fator de crescimento quando J sobe de verdade (padrão: 1.35).")
    g.add_argument("--tol_melhora_J", dest="improve_tol_J", type=float, default=0.0004,
                   help="Melhora mínima de J para aceitar um movimento; abaixo disso é ruído (padrão: 0.0004).")
    g.add_argument("--fator_reducao_inversao", dest="reverse_shrink_factor", type=float, default=0.45,
                   help="Fator de redução quando a direção do melhor movimento inverte (padrão: 0.45).")
    g.add_argument("--J_perto_topo", dest="near_top_J", type=float, default=0.985,
                   help="Acima deste J o passo quase não cresce (padrão: 0.985).")
    g.add_argument("--fator_crescimento_topo", dest="near_top_grow_factor", type=float, default=1.03,
                   help="Fator de crescimento perto do topo (padrão: 1.03).")
    g.add_argument("--J_modo_fino", dest="fine_mode_J", type=float, default=0.985,
                   help="Acima deste J passos finos são permitidos (padrão: 0.985).")
    g.add_argument("--piso_passo_longe_topo", dest="not_top_floor_deg", type=float, default=2.0,
                   help="Piso de passo enquanto J < --J_modo_fino, em graus (padrão: 2).")
    g.add_argument("--passo_escape", dest="escape_step_deg", type=float, default=5.0,
                   help="Passo para escapar de platôs abaixo de --J_modo_fino, em graus (padrão: 5).")
    g.add_argument("--escala_passo_paddles", dest="paddle_step_scale", type=str, default="1:1.0,2:0.60,3:0.70",
                   help="Escala de passo por paddle, formato 1:1.0,2:0.6,3:0.7.")

    g = a.add_argument_group("Controlador adaptativo: busca multiescala")
    g.add_argument("--sem_multiescala", dest="disable_multiscale", action="store_true",
                   help="Desliga a busca multiescala (testa um único ±passo por paddle).")
    g.add_argument("--J_inicio_multiescala", dest="multiscale_start_J", type=float, default=0.985,
                   help="Acima deste J testa vários passos por paddle (padrão: 0.985).")
    g.add_argument("--passos_multiescala", dest="multiscale_steps", type=str, default="1.0,0.40,0.15,0.05",
                   help="Passos testados na busca multiescala, em graus, antes da escala do paddle.")

    g = a.add_argument_group("Controlador adaptativo: HOLD por paddle")
    g.add_argument("--sem_hold", dest="disable_hold", action="store_true",
                   help="Desliga o HOLD; os paddles continuam sempre testando ±passo.")
    g.add_argument("--hold_J_min", dest="hold_min_J", type=float, default=0.997,
                   help="O HOLD só é permitido acima deste J (padrão: 0.997, ~99.85%%).")
    g.add_argument("--hold_ciclos", dest="hold_count_limit", type=int, default=6,
                   help="Avaliações seguidas no passo mínimo, sem melhora, antes do HOLD (padrão: 6).")
    g.add_argument("--hold_queda_J", dest="hold_drop_J", type=float, default=0.006,
                   help="Queda de J, relativa ao melhor J global, que tira do HOLD (padrão: 0.006).")
    g.add_argument("--passo_retomada", dest="reacquire_step_deg", type=float, default=3.0,
                   help="Passo mínimo ao sair do HOLD, em graus (padrão: 3).")

    g = a.add_argument_group("Controlador adaptativo: trava de saturação (SAT_HOLD)")
    g.add_argument("--sem_trava_saturacao", dest="disable_saturation_lock", action="store_true",
                   help="Desliga a trava global de saturação.")
    g.add_argument("--eficiencia_saturacao", dest="saturation_eff", type=float, default=0.999,
                   help="Eficiência do canal alvo que trava o MPC; 0.999 = 99.9%% (padrão: 0.999).")
    g.add_argument("--saturacao_queda_J", dest="saturation_release_drop_J", type=float, default=0.006,
                   help="Queda de J, relativa ao melhor J saturado, que destrava (padrão: 0.006).")
    g.add_argument("--passo_retomada_saturacao", dest="saturation_reacquire_step_deg", type=float, default=2.0,
                   help="Passo ao sair da trava de saturação, em graus (padrão: 2).")

    a.set_defaults(func=cmd_serie)

    # -------------------------------------------------------------- varredura
    pi = sub.add_parser("varredura", help="Varre cada paddle e mede o impacto num detector ou em S1/S2.")
    add_ads_opts(pi)
    add_mpc_opts(pi)
    pi.add_argument("--detector", dest="base", type=str, default="h",
                    choices=["h", "v", "d", "a", "l", "r", "s1", "s2"],
                    help="Métrica observada: um detector ou S1/S2 (padrão: h).")
    pi.add_argument("--passo", dest="step", type=int, default=8,
                    help="Passo da varredura, em graus inteiros (padrão: 8).")
    pi.add_argument("--espera_s", dest="settle_s", type=float, default=0.05,
                    help="Espera após cada movimento, em s (padrão: 0.05).")
    pi.add_argument("--pasta", dest="save_dir", type=str, default=DEFAULT_SAVE_DIR,
                    help="Pasta de saída dos CSV.")
    pi.add_argument("--salvar_ranking", dest="save_csv", action="store_true",
                    help="Salva pad_min.csv com o ranking de impacto dos paddles.")
    pi.add_argument("--salvar_varredura", dest="save_scan_csv", action="store_true",
                    help="Salva todas as leituras da varredura em CSV.")
    pi.set_defaults(func=cmd_varredura, ads_io_delay_s=0.0)

    # -------------------------------------------------------- varredura_geral
    pg = sub.add_parser("varredura_geral", help="Varre os 3 paddles medindo H, V, D, A, S1 e S2 (ida e volta).")
    add_ads_opts(pg)
    add_mpc_opts(pg)
    pg.add_argument("--passo", dest="step", type=int, default=8,
                    help="Passo da varredura, em graus inteiros (padrão: 8).")
    pg.add_argument("--espera_s", dest="settle_s", type=float, default=0.8,
                    help="Espera em cada posição antes de ler, em s (padrão: 0.8).")
    pg.add_argument("--ciclos", dest="cycles", type=int, default=1,
                    help="Número de repetições da varredura por paddle (padrão: 1).")
    pg.add_argument("--sem_volta", dest="no_back_sweep", action="store_true",
                    help="Faz só a ida (0 -> 160 graus), sem a volta.")
    pg.add_argument("--local", dest="place", type=str, default="",
                    help="Rótulo opcional incluído no nome do arquivo.")
    pg.add_argument("--pasta", dest="save_dir", type=str, default=DEFAULT_SAVE_DIR,
                    help="Pasta de saída do CSV.")
    pg.add_argument("--salvar", dest="save_csv", action="store_true",
                    help="Salva todas as leituras em CSV.")
    pg.set_defaults(func=cmd_varredura_geral, ads_io_delay_s=0.0)

    # ------------------------------------------------------------ compensacao
    c = sub.add_parser("compensacao", help="Compensação simples: move os paddles enquanto o detector passar do limiar.")
    add_ads_opts(c)
    add_mpc_opts(c)
    c.add_argument("--limiar", dest="threshold", type=float, required=True,
                   help="Tensão limite do detector, em V. Acima dela os paddles se movem.")
    c.add_argument("--detector", dest="base", type=str, default="h", choices=["h", "v", "d", "a", "l", "r"],
                   help="Detector monitorado (padrão: h).")
    c.add_argument("--espera_s", dest="settle_s", type=float, default=0.02,
                   help="Espera após cada movimento, em s (padrão: 0.02).")
    c.add_argument("--pasta", dest="save_dir", type=str, default=DEFAULT_SAVE_DIR,
                   help="Pasta onde está o pad_min.csv gerado por 'varredura'.")
    c.add_argument("--limite_min", dest="bounds_min", type=float, default=0.0,
                   help="Posição mínima dos paddles, em graus (padrão: 0).")
    c.add_argument("--limite_max", dest="bounds_max", type=float, default=160.0,
                   help="Posição máxima dos paddles, em graus (padrão: 160).")
    c.set_defaults(func=cmd_compensation, ads_io_delay_s=0.002)

    # ------------------------------------------------------------------ mover
    m = sub.add_parser("mover", help="Move um paddle para uma posição absoluta.")
    add_mpc_opts(m)
    m.add_argument("--paddle", type=int, choices=[1, 2, 3], required=True,
                   help="Paddle a mover (1, 2 ou 3).")
    m.add_argument("--posicao", dest="pos", type=float, required=True,
                   help="Posição de destino, em graus (0 a 170).")
    m.add_argument("--espera_s", dest="settle_s", type=float, default=0.2,
                   help="Espera após o comando, em s (padrão: 0.2).")
    m.set_defaults(func=cmd_move)

    # Na ajuda (-h), mostra o nome em português no lugar do nome interno (dest).
    for subparser in sub.choices.values():
        for action in subparser._actions:
            if action.option_strings and action.nargs != 0 and action.metavar is None and not action.choices:
                action.metavar = action.option_strings[0].lstrip("-").upper()

    return p


def apply_controller_defaults(args):
    """Preenche os parâmetros de 'serie' que dependem do controlador escolhido."""
    for key, value in PADROES_POR_CONTROLADOR[args.controller].items():
        if getattr(args, key, None) is None:
            setattr(args, key, value)
    args.paddles = parse_paddle_order(args.paddle_order)


def main():
    parser = build_parser()
    args = parser.parse_args()

    # Endereço padrão do ADS1115 quando --endereco não é dado.
    if hasattr(args, "addr") and not args.addr:
        args.addr = list(DEFAULT_ADDRS)

    if args.cmd == "serie":
        args.save_mode = {"sim": "on", "nao": "off", "alternar": "toggle"}[args.save_mode]
        apply_controller_defaults(args)

    args.func(args)


if __name__ == "__main__":
    main()
