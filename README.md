# birdman-sim-physics

## 目的

本 crate は、鳥人間飛行シミュレータの物理エンジンと機体・環境モデルを、ゲーム側の都合から独立に評価・再利用するための基盤である。飛行力学、空力モデル、水面接触、尾翼制御則、定常滑空の平衡計算を、プラットフォーム非依存の純粋な計算として提供する。

## 構成

- 数学基盤: `math`（座標系、四元数、慣性テンソル）
- 空力: `aerodynamics`、`aerodynamics_contract`（静的ポーラ、ハイブリッドモデル、地面効果）
- 運動: `dynamics`（剛体運動、荷重、エネルギー）
- 環境: `wind_field`（風場）
- 接触: `contact`（水面接触の検出と分数時刻の確定）
- 飛行ステップ: `tail_simulation`（1 tick の飛行進行）
- 制御: `flight_control`、`tail_control`（アクチュエータ、尾翼制御則）
- 平衡: `steady_glide`（定常滑空のトリム）
- 境界モジュール: `launch`（合成重心における発進条件と初期状態変換）、`telemetry`（合成重心テレメトリとオイラー角分解）

## 性質

- `no_std` であり、時計、I/O、乱数、プラットフォーム接口を持たない。全ての入力は明示的な値として渡される。
- 物理 tick は 100 Hz 固定であり（`PHYSICS_HZ`）、物理方程式と積分意味論の版は `PHYSICS_MODEL_VERSION` で識別する。
- Verus による形式証明コードをモジュール内に保持し、`verus-proof` feature で有効化する。

## 出自

本 crate は tokutori/pr-simulator-game-1 の `birdman-game-core` から、物理側10モジュール（math、aerodynamics、aerodynamics_contract、dynamics、wind_field、contact、tail_simulation、steady_glide、flight_control、tail_control）を切り出して成立した。切り出し時点の原典は同 repo の commit `2756612c` である。切り出しに伴う境界調整の詳細は `EXTRACTION_NOTES.md` に記録する。

## 版管理の方針

- `PHYSICS_MODEL_VERSION`: 物理方程式と積分意味論の版である。飛行挙動を変える変更では必ず上げる。消費側は記録・再現の同一性判定にこの値を用いる。
- crate 版数（`Cargo.toml` の `version`）: 公開 API の版である。1.0 未満の間は破壊的変更で minor、互換な追加・修正で patch を上げる（Cargo の semver 慣行）。1.0 以降は破壊的変更で major、互換な追加で minor、修正で patch を上げる。物理意味論の変更とは独立に管理する。
- 消費側の固定方法: 消費 repo は git 依存の rev 固定で取り込む。tag や branch への追随は行わない。
