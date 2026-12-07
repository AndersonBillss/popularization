# Stable Cosserat Rods アルゴリズム詳細解説

論文: **Hsu, Wang, Wu, Yuksel. "Stable Cosserat Rods." SIGGRAPH 2025**
公式実装: https://github.com/jerry060599/YarnBall

本ドキュメントは [`src/physics/stableCosserat.ts`](src/physics/stableCosserat.ts) の実装を、論文式と対応付けながら段階的に説明します。

---

## 0. 全体像（30秒で理解する）

Cosseratロッドは、**頂点位置 x_i** と **セグメント向き q_i (四元数)** で記述される細長い弾性体。

```
頂点:        x_0 ──── x_1 ──── x_2 ──── x_3 ──── x_4
セグメント:      ↑(q_0)   ↑(q_1)   ↑(q_2)   ↑(q_3)
```

各セグメントは長さ `l_rest` を持ち、向き q_i は「(0,0,1) を q_i で回転した方向 = セグメントの軸方向」。

### 解くべき問題（陰的Euler 1 ステップ）

```
minimize  (1/2h²)|x - y|²_M + (1/2h²)|q - w|²_J + E_total(x, q)
subject to |q_i| = 1 ∀i
```

- y = x + h·v + h²·g （慣性予測位置）
- E_total = ストレッチエネルギー + 曲げねじりエネルギー

### 論文の3つの工夫

1. **位置と向きを分離して解く** — 同時最適化は重い
2. **向きは準静的解** — 角運動量 (J) を無視 (細いロッド前提)
3. **向き更新を閉形式で解く** — λ ≈ |v| + |b| の近似

これにより 4 イテレーションで XPBD の 1000 イテレーションを上回る精度。

---

## 1. データ構造

| 物理量 | コード | 単位 |
|---|---|---|
| 頂点位置 | `rod.positions[i*3 .. i*3+2]` | m |
| 頂点速度 | `rod.velocities[i*3 .. i*3+2]` | m/s |
| セグメント向き | `rod.orientations[s*4 .. s*4+3]` | (xyzw) 単位四元数 |
| セグメント連結 | `rod.segments[s*2 .. s*2+1]` | (vertA, vertB) |
| 曲げペア | `rod.bendingPairs[b*2 .. b*2+1]` | (segA, segB) |
| 休止相対回転 | `rod.restBends[b*4 .. b*4+3]` | conj(q_sA_init)·q_sB_init |
| ストレッチ剛性 | `rod.k_ss` | N |
| 曲げねじり剛性 | `rod.k_bt` | N·m² |

---

## 2. エネルギー

### 2.1 ストレッチ・せん断エネルギー (論文 Eq. 5)

```
E_ss_i = (k_ss / 2) · |C_ss_i|²
C_ss_i = (x_{i+1} - x_i) / l - d_3(q_i)
```

ここで `d_3(q) = q·e_3·conj(q)` はクォータニオン q による (0,0,1) の回転 = セグメント方向。

**意味:** 「実際のセグメント方向 (`x_b - x_a`) が、向き q が示す方向 (d_3) と一致するべき」

### 2.2 曲げ・ねじりエネルギー (論文 Eq. 5)

```
E_bt_pair = (k_bt / 2) · |C_bt|²
C_bt = conj(q_a) · q_b - φ · q0
```

- q0 = conj(q_a_init) · q_b_init は休止時の相対回転
- φ ∈ {+1, -1} は四元数の双極性 (q と -q は同じ回転) のうち近い方を選ぶ符号 (Eq. 4)

**意味:** 「隣接セグメントの相対回転 (conj(q_a)·q_b) が、休止時の相対回転 q0 と一致するべき」

---

## 3. アルゴリズム本体（論文 Algorithm 2）

```
Input:  x_t, v_t, q_t, ω_t, dt, N_iter
Output: x_{t+1}, v_{t+1}, q_{t+1}

# (S1) 慣性予測
y_i = x_t,i + dt · v_t,i + dt² · g_i

# (S2) 反復
for n = 1..N_iter:
    # (S2.1) 位置更新 (各頂点 VBD: per-vertex Newton)
    for each vertex i:
        f_i = m_i/dt² · (x_i - y_i) + Σ ストレッチ勾配
        H_i = m_i/dt² + Σ k_ss/l²        (対角)
        x_i -= H_i⁻¹ · f_i

    # (S2.2) 向き更新 (各セグメント Gauss-Seidel)
    for each segment s:
        v = -2·k_ss/l · (x_b - x_a)        # 純粋四元数
        b = Σ_{隣接ペア} k_bt · φ · q_other · q0_orient
        λ = |v| + |b|
        q_s = normalize( v·b·e_3 + λ·b )

# (S3) 速度更新
v_{t+1,i} = (x_{t+1,i} - x_t,i) / dt
```

---

## 4. 各ステップの詳細

### 4.1 慣性予測 (S1)

**実装** ([`stableCosserat.ts`](src/physics/stableCosserat.ts#L80-95)):
```typescript
yIner[i*3]   = positions[i*3]   + velocities[i*3]   * dt + gravity[0] * dt²
yIner[i*3+1] = positions[i*3+1] + velocities[i*3+1] * dt + gravity[1] * dt²
yIner[i*3+2] = positions[i*3+2] + velocities[i*3+2] * dt + gravity[2] * dt²
positions[i] = yIner[i]   // 反復の初期値
```

これは「外力（重力等）だけ受けたらどこに行くか」の予測。

### 4.2 位置更新 (S2.1) — VBD per-vertex Newton

各頂点 i ごとに独立に 1次Newton ステップを取る (Chen et al. 2024 VBD)。
論文 Eq. 29 により、向きを準静的に解いた後では Hessian は対角になる:

```
H_i = (m_i/dt² + Σ_{隣接 seg} k_ss/l²) · I_3   (3×3 対角)
```

勾配 (= 力 × -1) は:
```
∇G_i = m_i/dt² · (x_i - y_i)
     + Σ_{seg} ±(k_ss/l) · C_ss        (符号は頂点が seg の始点なら -, 終点なら +)
```

更新:
```
x_i ← x_i - H_i⁻¹ · ∇G_i
```

**実装** ([`stableCosserat.ts`](src/physics/stableCosserat.ts#L106-148)): 約 40 行。
すべての頂点を順番にスイープ (Gauss-Seidel)。

### 4.3 向き更新 (S2.2) — 閉形式 λ 近似

これが**論文の核心**。各セグメントの向き q_s を独立に最適化するが、
単位四元数制約 |q|=1 のもとで Lagrange 乗数 λ の閉形式解を使う。

#### 4.3.1 v ベクトル: ストレッチからの寄与

```
v = -2·k_ss/l · (x_b - x_a)
```

これは論文 Eq. 13 のストレッチ項で、純粋四元数 (x, y, z, 0) として扱う。

**直感:** 現在のセグメント方向 (x_b - x_a) と逆向きのトルク。
向き q を回転させて d_3(q) を (x_b - x_a) に揃えようとする力。

**実装** ([`stableCosserat.ts`](src/physics/stableCosserat.ts#L161-167)):
```typescript
const factor = -2 * rod.k_ss / l
const vx = factor * (positions[b*3]   - positions[a*3])
const vy = factor * (positions[b*3+1] - positions[a*3+1])
const vz = factor * (positions[b*3+2] - positions[a*3+2])
```

#### 4.3.2 b ベクトル: 曲げねじりからの寄与

```
b = Σ_{隣接ペア} k_bt · φ · q_other · q0_orient
```

ここで `q0_orient` はペア内での自分の位置（先頭/末尾）で変わる:

| 自分の位置 | q0_orient | 公式コード |
|---|---|---|
| ペアの **先頭** (sA) | `conj(q0_pair)` | `qRest.inverse()` |
| ペアの **末尾** (sB) | `q0_pair` | `qRest` |

**注意:** 論文 Eq. 12 / Eq. 17 では両方 `conj(q0)` と書かれていますが、これは誤植です。
公式コードと数学的 derivation により、上記が正しい (詳細は本リポジトリの ALGORITHM.md と PR 履歴参照)。

**直感:** 隣接セグメントが今 q_other の向きにあるので、
休止時の相対回転 q0 を保とうとすると、自分は q_other · q0 の向きにあるべき。

**実装** ([`stableCosserat.ts`](src/physics/stableCosserat.ts#L170-220)):
各曲げペアを巡回し、b の 4 成分を加算。

#### 4.3.3 λ の近似 (論文 Eq. 22)

```
λ ≈ |v| + |b|
```

正確な λ は 4 次方程式の解だが、上記近似で十分な精度。
論文 Sec. 3.3 で「材料則として well-defined (休止姿勢を保つ)」が証明されている。

#### 4.3.4 閉形式での q 更新 (論文 Eq. 18)

```
q_new = (v · b · e_3 + λ · b) / (λ² - |v|²)
```

分母はスカラーなので、最終的に 4D ベクトル `(v·b·e_3 + λ·b)` を正規化するだけでよい。

**実装** ([`stableCosserat.ts`](src/physics/stableCosserat.ts#L227-260)):
v は純粋四元数として b·e_3 と乗算 (Hamilton 積)、その後 λ·b を加算、最後に正規化。

### 4.4 速度更新 (S3)

```
v_{t+1,i} = (x_{t+1,i} - x_t,i) / dt
```

シンプルに位置の差分から速度を再計算 (verlet 風)。
本実装ではここに **ダンピング係数** を乗算（論文では別 Addendum で扱う）。

---

## 5. なぜこのアルゴリズムが速いのか

| 従来法 | 必要な反復数 (cantilever 例) | 計算特性 |
|---|---|---|
| **XPBD** | 1000+ | 局所投影、高剛性で収束遅い |
| **DER (Discrete Elastic Rods)** | 1 (ただし大域 Newton) | 大域線形系を Newton で解く、CPUで重い |
| **Stable Cosserat (本論文)** | 4 | 局所閉形式解、並列化容易 |

**鍵:**
- 単位四元数制約を Lagrange 乗数 λ で扱う
- λ の解析近似 |v|+|b| が高精度かつ安定
- per-segment で独立 → GPU で trivially parallel

---

## 6. 既知の制限

| 制限 | 影響 | 回避策 |
|---|---|---|
| 異方性剛性に未対応 | スカラー剛性のみ | 将来課題 (論文 Sec. 7) |
| Sag-free 初期化との互換性 | 初期姿勢調整不可 | 別途実装が必要 |
| モーター駆動運動 | 角運動量無視のため | 関節制御不可 |
| 近似 λ の剛性正規化 | 同 k 値で挙動が異なる可能性 | exact λ iteration (Sec. 3.4) |

---

## 7. 本実装と論文/公式の差分

| 項目 | 論文 | 公式コード | 本実装 |
|---|---|---|---|
| 基底軸 (segment direction) | e_3 = (0,0,1) | e_1 = (1,0,0) | **e_3** (論文準拠) |
| Eq. 12 末尾側の q0 表記 | `conj(q0)` (誤植?) | `qRest` (=q0) | **q0** (公式準拠) |
| 接触応答 | IPC | IPC | **なし** |
| 摩擦 | Coulomb 近似 | Coulomb 近似 | **なし** |
| 並列化 | GPU (CUDA) | GPU (CUDA) | **JS 逐次** |
| ダンピング | 無 (Addendum: 粘性版あり) | Rayleigh 風 | **速度比例** (簡易) |

---

## 参考

- 論文 PDF: https://jerryhsu.io/wp-content/uploads/2025/05/Sig25__Stable_Cosserat_Rods.pdf
- 公式実装: https://github.com/jerry060599/YarnBall
- 著者ページ: https://jerryhsu.io/projects/StableCosseratRods/
