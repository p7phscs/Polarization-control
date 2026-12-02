# Polarization-control

Controle automático de polarização com Raspberry Pi, ADS1115 e Thorlabs MPC320.

Código usado na dissertação para medir e estabilizar a polarização em fibra
óptica. Quatro fotodetectores (H, V, D, A) são lidos por um conversor
**ADS1115** num **Raspberry Pi**. Um controlador motorizado **Thorlabs MPC320**
(3 paddles) corrige a polarização em malha fechada.

Todo o código está em um único arquivo: [`pola_control.py`](pola_control.py).
Ele junta as duas versões usadas no laboratório:

- **controlador adaptativo:** passo adaptativo, busca multiescala e travas HOLD/SAT_HOLD;
- **controlador simples, threads e varreduras com S1/S2:** aquisição e controle em
  threads separadas, seleção dos paddles ativos e varredura geral.

---

## Hardware

| Componente | Função | Ligação |
|---|---|---|
| Raspberry Pi | executa o controle | — |
| ADS1115 (0x48) | lê os detectores | A0 = H, A1 = V, A2 = D, A3 = A |
| 2º ADS1115 (opcional) | lê L e R | A0 = L, A1 = R |
| Thorlabs MPC320 | 3 paddles (λ/4, λ/2, λ/4) | USB (padrão `/dev/ttyUSB0`) |

## Instalação

```bash
git clone https://github.com/p7phscs/Polarization-control.git
cd Polarization-control
python3 -m venv .venv
source .venv/bin/activate
pip install ADS1x15-ADC qmi
```

O I2C precisa estar habilitado no Raspberry Pi (`sudo raspi-config` → Interface Options → I2C).
A biblioteca QMI exige Python 3.11 ou mais recente.

> O script tenta importar `tools.utils.get_port` para achar a porta do MPC320
> pelo VID/PID USB. Esse módulo é do ambiente do laboratório e **não** faz parte
> deste repositório. Sem ele, o script usa `/dev/ttyUSB0` ou a porta passada em
> `--porta_mpc`.

---

## Uso

```bash
python3 pola_control.py <subcomando> [opções]
python3 pola_control.py <subcomando> -h      # lista completa de opções
```

| Subcomando | O que faz |
|---|---|
| `serie` | Grava a série temporal (H, V, D, A, S1, S2) e, com `--otimizar`, controla os paddles |
| `varredura` | Varre cada paddle de 0° a 160° e mede o impacto num detector ou em S1/S2 |
| `varredura_geral` | Varre os 3 paddles (ida e volta) medindo H, V, D, A, S1 e S2 |
| `compensacao` | Compensação simples por limiar num único detector |
| `mover` | Move um paddle para uma posição absoluta |

### Exemplos

```bash
# Só medir (sem mover nada) por 2 minutos
python3 pola_control.py serie --duracao 120

# Controle adaptativo: minimizar H (maximizar V) por 10 minutos
python3 pola_control.py serie --otimizar --minimizar h --duracao 600

# Controle simples, usando só os paddles 1 e 3
python3 pola_control.py serie --otimizar --controlador simples --paddles 1,3 --duracao 600

# Rótulo no nome dos arquivos e salvamento manual ('s' liga/desliga, 'q' sai)
python3 pola_control.py serie --otimizar --local EQL-CTG-PBS --salvar alternar --duracao 3600

# Varredura de impacto dos paddles em S1, salvando ranking e leituras
python3 pola_control.py varredura --detector s1 --salvar_ranking --salvar_varredura

# Varredura geral (ida e volta, 2 ciclos), salvando CSV
python3 pola_control.py varredura_geral --passo 8 --ciclos 2 --salvar

# Compensação por limiar (roda até Ctrl+C)
python3 pola_control.py compensacao --detector h --limiar 0.05

# Mover o paddle 2 para 45°
python3 pola_control.py mover --paddle 2 --posicao 45
```

Por padrão os arquivos são salvos em `medidas/`, dentro da pasta onde o comando
é executado. Use `--pasta` para mudar o destino.

---

## Arquitetura do `serie`

```
 ┌───────────────────────┐   amostras    ┌──────────────────────┐
 │ thread de AQUISIÇÃO   │──────────────▶│ estado compartilhado │
 │ (única que usa o ADS) │               └──────────┬───────────┘
 │ grava toda amostra    │                          │ amostras novas
 │ no timeseries.csv     │                          ▼
 └───────────────────────┘               ┌──────────────────────┐
                                         │ thread de CONTROLE   │──▶ MPC320
                                         │ (única que usa o MPC)│
                                         │ grava controller.csv │
                                         └──────────────────────┘
       thread principal: imprime o estado, trata o teclado, encerra após --duracao
```

- A **aquisição** lê H, V, D, A sem parar e grava cada amostra. A série temporal
  continua completa durante os movimentos do MPC.
- Para medir J, o **controle** espera `--n_medias` amostras **novas**, concluídas
  depois do fim da espera do movimento, e faz a média dos J de cada amostra.

---

## Métrica de controle

Para `--minimizar h` (base `HV_VMAX`):

$$
J = \frac{V - H}{V + H} \;-\; w\,\frac{|D - A|}{D + A}
$$

O primeiro termo vale +1 quando toda a luz está em V (ele é igual a −S1). O segundo
penaliza o desequilíbrio da base oposta, com w = `--peso_erro_oposto`. Com w = 0,
a eficiência do canal alvo é $V_n = (J+1)/2$.

| `--minimizar` | Base | Maximiza | Penaliza |
|---|---|---|---|
| `h` | `HV_VMAX` | V (−S1) | D ≠ A |
| `v` | `HV_HMAX` | H (+S1) | D ≠ A |
| `d` | `DA_AMAX` | A (−S2) | H ≠ V |
| `a` | `DA_DMAX` | D (+S2) | H ≠ V |

## Os dois controladores

Os dois otimizam **um paddle por ciclo**, na ordem de `--paddles`, com busca de 3
pontos: medem J no centro, em `centro + passo` e em `centro − passo`, e vão para a
posição de maior J. Cada um usa seus valores padrão da versão de laboratório
correspondente:

| Parâmetro | `adaptativo` (padrão) | `simples` |
|---|---|---|
| `--paddles` | 1,3,2 | 1,2,3 |
| `--n_medias` | 10 | 2 |
| `--peso_erro_oposto` | 0,25 | 0 |
| `--passo_fino` | 0,30° | 0,8° |
| `--modo_espera` | auto | fixo |
| `--freq_controle` | 20 Hz | sem limite |
| `--imprimir_cada_s` | 1,0 s | 0,2 s |
| `--atraso_ads_s` | 0,002 s | 0 |

Qualquer um desses valores pode ser trocado na linha de comando.

### Simples

O passo depende só de J, pelo erro 1 − J:

| 1 − J | Passo |
|---|---|
| > 0,40 | `--passo_grande` (12°) |
| > 0,20 | `--passo_medio` (6°) |
| > 0,08 | `--passo_pequeno` (2°) |
| ≤ 0,08 | `--passo_fino` (0,8°) |

Não há memória entre ciclos. O controle nunca para: perto do topo, ele continua
testando ±`--passo_fino`.

### Adaptativo

- **Passo de partida** por faixas de J: > 0,97 → fino; > 0,90 → pequeno;
  > 0,70 → médio; senão grande.
- **Passo adaptativo por paddle:** cresce (×1,35, ou ×1,03 perto do topo) enquanto
  J sobe. Encolhe (×0,55) quando o centro vence ou a melhora é menor que
  `--tol_melhora_J`, e ×0,45 quando a direção inverte. Abaixo de `--J_modo_fino`,
  o passo nunca é menor que `--piso_passo_longe_topo` (2°). Cada paddle tem uma
  escala própria (`--escala_passo_paddles`).
- **Busca multiescala:** com J ≥ `--J_inicio_multiescala` (0,985), o paddle testa
  uma escada de passos (`--passos_multiescala`, padrão ±1,0 / ±0,40 / ±0,15 / ±0,05°),
  voltando ao centro entre uma escala e outra.
- **SAT_HOLD (global):** entra quando J ≥ 2·`--eficiencia_saturacao` − 1 (J ≥ 0,998
  para 99,9%), medido no centro ou em qualquer ponto testado. Todos os paddles
  param e o código só lê. Sai quando J cai `--saturacao_queda_J` (0,006) abaixo do
  melhor J saturado.
- **HOLD (por paddle):** entra quando o paddle passa `--hold_ciclos` (6) avaliações
  seguidas com J ≥ `--hold_J_min` (0,997), passo já no mínimo e nenhuma melhora
  real. Sai quando J cai `--hold_queda_J` (0,006) abaixo do melhor J global.

As duas travas têm histerese: entre o limiar de entrada e o de saída, o MPC
continua parado. O programa só termina ao fim de `--duracao`, com Ctrl+C ou com a
tecla `q` (modo `alternar`).

### Detalhes comuns

- O MPC320 é comandado **sem bloqueio**: só `move_absolute()` seguido de uma espera.
  No modo `auto`, a espera é `max(--espera_s, Δθ/velocidade + --espera_extra_s)`; no
  modo `fixo`, é só `--espera_s`. O status do hardware nunca é consultado, e a
  posição usada é a última comandada.
- Se a soma da base ativa (H+V ou D+A) estiver abaixo de `--sinal_minimo`, o ciclo
  não move nada e o log registra `safe_no_move`.

---

## Arquivos gerados

Quando `--local` é dado, o rótulo entra no nome: `timeseries_<local>_<data>.csv`.

**`timeseries_<data>.csv`**: uma linha por amostra da thread de aquisição.

| Coluna | Significado |
|---|---|
| `t` | tempo desde o início (s) |
| `amostra`, `fs_hz` | índice da amostra e taxa instantânea de aquisição |
| `ten_h, ten_v, ten_d, ten_a` | tensões dos detectores (V) |
| `Hn, Vn, Dn, An` | potências normalizadas por base (H/(H+V), …) |
| `HVsum, DAsum` | somas brutas H+V e D+A (V) |
| `S1n, S2n` | (H−V)/(H+V) e (D−A)/(D+A) |
| `J_inst` | J calculado nesta amostra |
| `J_ctrl` | J da última decisão do controle (média de `--n_medias`) |
| `cmd_ch1..3` | posição comandada de cada paddle (graus) |
| `passo_graus, paddle, acao` | último passo, paddle e decisão do controle |

**`controller_<data>.csv`** (só com `--otimizar`): uma linha por ciclo de controle,
com `paddle, controlador, base, J_antes, J_depois, passo_graus, S1/S2 antes e depois,
cmd_ch1..3, acao`. Exemplos de valores da coluna `acao`: `CH1+`, `CH3 center`,
`MULTI_uphill`, `MULTI_no_gain`, `ENTER_HOLD`, `SAT_HOLD`, `SAT_RELEASE`,
`safe_no_move`.

**`varredura`** gera `pad_min.csv` (ranking) e `power_scan_<métrica>_<data>.csv`.
**`varredura_geral`** gera `power_impact_geral_<data>.csv`.

---

## Diferenças em relação às versões usadas no laboratório

**Em relação à versão com controlador adaptativo (`control_stokes2.py`):**

1. O `serie` passou de laço único para **threads**. Na versão antiga, a série
   temporal ficava sem amostras enquanto o controle testava ±passo. Agora a
   aquisição não para. O algoritmo de decisão é o mesmo.
2. A medida de J passou a usar `--n_medias` amostras novas da thread de aquisição,
   em vez de leituras diretas do ADS. Cada amostra continua sendo uma leitura
   completa de H, V, D e A.
3. **Correção:** `S2n` sobrescrevia `S1n`, e as duas colunas do CSV antigo continham
   (D−A)/(D+A). O controle não era afetado. **Para dados antigos, recupere S1 por
   `S1n = Hn − Vn`.**
4. **Correção:** `compensation` não iniciava (`NameError`).
5. Removido o refinamento parabólico, que nunca era chamado. As opções
   `--enable_parabolic_refine` e `--parabolic_*` não tinham efeito.
6. `--ordem_paddles` virou `--paddles`, que também aceita subconjuntos (ex.: `1,3`).
7. O CSV de controle agora tem uma linha por decisão, em vez de uma por iteração
   do laço.

**Em relação à versão anterior deste repositório (`pola_control.py` com threads, comandos em inglês):**

1. **Correção:** o score usado na decisão vinha só da **última** amostra, e `--navg`
   só entrava na média de S1/S2 do log. Agora J é a média das `--n_medias` amostras.
2. **Correção:** depois de mover, a medida usa apenas amostras concluídas depois do
   fim da espera.
3. **Correção:** `move` quebrava quando o MPC recusava o comando.
4. **Correção:** gravar e fechar o CSV ao mesmo tempo (modo `toggle`) podia derrubar a
   thread de aquisição. O gravador de CSV agora é seguro entre threads.
5. Removido o código de gráfico, que estava comentado, e as opções `--unit`,
   `--no_plot` e `--no_show`. A dependência de `numpy`/`matplotlib` saiu. A
   `varredura_geral` agora imprime a posição do máximo de cada canal.
6. O rótulo `--place` (padrão `EQL-CTG-PBS`) virou `--local`, opcional e vazio por padrão.

**Nas duas:** comandos e opções em português, pasta padrão `medidas/` e `--endereco`
corrigido (substitui o endereço padrão em vez de se somar a ele).

### Correspondência das opções

| Versão adaptativa | Versão com threads | Esta versão |
|---|---|---|
| `serie --optimize` | `serie --compensation` | `serie --otimizar` |
| — | — | `--controlador adaptativo` / `simples` |
| `--ordem_paddles` / `--paddle_order` | `--active_paddles 1 2 3` | `--paddles 1,2,3` |
| `--minimize` / `--control_basis` | `--minimize` / `--control_basis` | `--minimizar` / `--base_controle` |
| `--opposite_error_weight` | — | `--peso_erro_oposto` |
| `--navg` | `--navg` | `--n_medias` |
| `--duration` / `--save_dir` | `--duration` / `--save_dir` | `--duracao` / `--pasta` |
| `--save_mode on/off/toggle` | `--save_mode on/off/toggle` | `--salvar sim/nao/alternar` |
| `--print_every_s` | `--print_every` | `--imprimir_cada_s` |
| `--flush_every_rows` | `--flush_every` | `--gravar_cada_linhas` |
| `--loop_sleep_s` | `--period` | `--pausa_aquisicao_s` |
| `--control_hz` | `--control_sleep_s` | `--freq_controle` / `--pausa_controle_s` |
| — | `--measure_timeout_s` | `--timeout_medida_s` |
| — | `--place` | `--local` |
| `--settle_s` / `--settle_mode` | `--settle_s` | `--espera_s` / `--modo_espera auto/fixo` |
| `--bounds_min` / `--bounds_max` | `--bounds_min` / `--bounds_max` | `--limite_min` / `--limite_max` |
| `--step_large/medium/small/fine_deg` | idem | `--passo_grande/medio/pequeno/fino` |
| `--hold_min_J` / `--hold_count_limit` / `--hold_drop_J` | — | `--hold_J_min` / `--hold_ciclos` / `--hold_queda_J` |
| `--saturation_eff` / `--saturation_release_drop_J` | — | `--eficiencia_saturacao` / `--saturacao_queda_J` |
| `--multiscale_start_J` / `--multiscale_steps` | — | `--J_inicio_multiescala` / `--passos_multiescala` |
| `power_impactdet --base --step` | `power_impactdet --base --step` | `varredura --detector --passo` |
| — | `power_impact_geral --dwell --cycles --no_back_sweep` | `varredura_geral --espera_s --ciclos --sem_volta` |
| `compensation --threshold --base` | — | `compensacao --limiar --detector` |
| `move --paddle --pos` | `move --paddle --pos` | `mover --paddle --posicao` |
| `--serial_mpc` / `--mpc_velocity` | idem | `--porta_mpc` / `--velocidade_mpc` |
| `--addr` / `--gain` / `--bus` / `--datarate_idx` | idem | `--endereco` / `--ganho` / `--barramento` / `--taxa_idx` |

---

## Licença

Distribuído sob a licença MIT. Veja [`License.txt`](License.txt).
