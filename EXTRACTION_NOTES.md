# 切り出し作業記録

## 前提

- 原典: tokutori/pr-simulator-game-1 の commit `2756612c`、`crates/birdman-game-core`
- 成果物: standalone crate `birdman-sim-physics`（version 0.2.0、edition 2024、rust-version 1.97、license MIT）
- 依存: `libm =0.2.16`、`polycool =0.4.0`（contact/curve.rs が使用）、`vstd`（optional、`verus-proof` feature）。原典 core の依存のうち物理モジュールが実際に使うものだけを残した
- lints は原典 workspace の定義（`unsafe_code = "forbid"`、`missing_docs = "deny"`、clippy `all = "deny"`、verus_only の check-cfg）を crate 内へ移した

## 移動したモジュール

物理側10モジュール（math、aerodynamics（+配下）、aerodynamics_contract、dynamics、wind_field、contact（+配下）、tail_simulation（+配下）、steady_glide（+配下）、flight_control、tail_control（+配下））を原典からそのままコピーし、各モジュールの単体試験も併せて移動した。crate ルートの試験 `src/tests.rs` は物理項目のみを対象とするため併せて移動した。

`test_aircraft`（+配下）は `#[cfg(test)]` 専用の試験フィクスチャであり、tail_control と tail_simulation の試験が使用し、依存先は物理モジュールのみであるため、原典と同じく `#[cfg(test)]` モジュールとして含めた。

## 境界項目と解決

原典では物理モジュールが game 側分類の `scenario` モジュールを参照していた。参照項目はいずれも物理レベルの純粋導出であり、game ロジックではないため、小規模な境界モジュールへ verbatim に分離した。挙動の変更はない。

1. telemetry: `FlightTelemetry`、`FlightTelemetryError`、`derive_flight_telemetry`、`derive_flight_telemetry_with_velocity`、`flight_euler_angles`
   - 原典: `scenario.rs`（191–270行、272–350行、352–370行）
   - 参照元: `tail_simulation.rs:84, 871, 877`、`tail_simulation/sensors.rs:24`、`tail_simulation/contact_shape.rs:67`（本番経路）。試験経路として `contact_shape.rs:475, 618`、`numerical_tests.rs:211`、`protection_tests.rs:503`
   - 解決: 新モジュール `src/telemetry.rs` へ分離し、参照経路を `crate::scenario::` から `crate::telemetry::` へ書き換えた。公開 API は原典どおり crate ルートから再輸出する
2. launch: `CompositeCgLaunchConditions`、`flight_state_from_composite_cg_launch`、補助関数 `negate_ned_vector`、`map_math_error`（後二者は `pub(crate)`）
   - 原典: `scenario.rs`（4–93行、372–382行）
   - 参照元: `steady_glide.rs:1-5, 359-369`（本番経路。crate ルート経由の import のため steady_glide.rs 自体の変更は不要）
   - 解決: 新モジュール `src/launch.rs` へ分離し、crate ルートから再輸出した。telemetry 側の `map_math_error` 利用は `crate::launch::map_math_error` へ向けた
   - `FlightScenarioError`、`flight_state_during_launch_roll`、`prepare_scenario_launch`、`prepare_scenario_contact` は game 側に残る項目であり、移動していない。launch/telemetry の試験は原典 `scenario.rs` の試験モジュールから該当分（発進変換4件、telemetry 2件）を各モジュールへ移し、発進ロールの試験5件は移動していない

## 除外した項目

いずれも game 側の記録・セッション契約に属し、物理 crate へ game ロジックを引き込まないために除外した。通常 build と試験への影響はない。

1. `tail_simulation.rs` 末尾の `#[cfg(verus_only)] verus!` ブロック（原典1238–1332行）: 証明専用関数 `verify_contact_at_start_record_payload`、`verify_advanced_contact_at_start_record_payload`。`FlightRecord` への記録 payload を検証する関数であり、記録契約は game 側の所有である。本 crate の Verus 再検証時に、game 側 repo へ移すか物理側で完結させるかの判断が要る（未決の境界事項）
2. `contact/tests/tail_integration.rs`（ファイル全体）: `GameSession`、`TailFlightScenario`、`SessionScenarioIdentity`、`CourseAxis` を使う統合試験であり、記録の封印と採点を検証する game 側試験である。`contact/tests.rs` の `mod tail_integration;` 宣言も除去した
3. `tail_simulation/contact_shape.rs` の試験1件（`positive_fraction_contact_precedes_a_future_rk_wind_domain_failure`）の中の記録検証ブロック（原典458–501行）: `FlightRecord` へ begin/append/finalize し再生サンプルを照合する部分のみを除去し、前後の物理 assertion は原形のまま残した
4. `tail_simulation/protection_tests.rs` の記録変換 assertion（原典156–161行）: `FlightRecordTailInput::from_applied` の変換結果を照合する6行のみを除去し、試験本体は原形のまま残した
5. `contact/tests/numerical.rs` の scoring 利用: 誤差評価の物差しとしてのみ使うため、`course_distance_score`（軸 (1, 0)）の射影 [コース平行、横方向、水平純移動] を試験内局所関数 `course_score` へ置き換えた。計算式は原典 `scoring.rs:126-141` と同一であり、assertion の意味は変わらない

## 名称変更への追随

- doctest 内の crate 名参照を `birdman_game_core` から `birdman_sim_physics` へ書き換えた（`src/lib.rs` の `PHYSICS_HZ`、`src/aerodynamics/polar.rs:262`）

## 検証結果

- `cargo fmt --check`: 通過
- `cargo clippy --all-targets -- -D warnings`: 通過
- `cargo test --locked`: 単体試験 189 件通過・0 失敗、doctest 2 件通過・0 失敗
- Verus: 単体 verify が通過した。Verus 0.2026.10.04.426d8b0、証明 toolchain Rust 1.98.1 で、`cargo-verus verify -p birdman-sim-physics --features verus-proof --check-toolchain --fwd-verus-args-to roots -- --no-cheating --num-threads 1` を実行し、1908 verified、0 errors であった。引数を root crate へだけ転送する指定（`--fwd-verus-args-to roots`）が必須であり、欠くと依存の vstd 自体へ `--no-cheating` が適用されて失敗する

## 残件

- 本 crate 単体での Verus 証明ゲートの正式化（CI への組み込み、negative control の対応）。原典の check-verus は monorepo の core と runtime を同時対象とし、repo ルートの `proofs/rejections.rs` を negative control とするため、そのままでは流用できない。単体 verify 自体は上記のとおり通過済みである
- 上記「除外した項目」1 の証明専用関数の帰属判断
- 原典側の対応する移動（core の二分）自体は本作業の範囲外であり、pr-simulator-game-1 側の変更は行っていない
