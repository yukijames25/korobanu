# korobanu（転ばぬ）

MuJoCo で出したロボット設計の数値を、解析解と突き合わせて検算するツールです。

*Verify MuJoCo robot designs against closed-form answers, and catch CAD-export pitfalls.*

![korobanu: シミュレーションの数値を、信じる前に検算する。](assets/hero.png)

AI に MuJoCo でロボットを設計・改造してもらうと、それらしい数値はすぐ返ってきます。ところが、その数値が正しいかどうかは誰も確かめていません。メッシュが mm のまま読み込まれている、質量を書き忘れた部品が水の密度で計算されている、メッシュの慣性が既定値 `legacy` のままで誤っている、初期姿勢で部品がめり込んでいる、関節軸が逆を向いている。こうした誤りがあってもシミュレーションは普通に動き、間違った結論が出てきます。

korobanu は、移動ロボット（シャーシ + 2 リンクアーム）の設計を MuJoCo で試験し、結果の数値を 1 つずつ解析解の隣に並べます。あわせて、CAD から書き出した MJCF によくある誤りを、シミュレーションを動かさずに監査します。AI に設計を任せても、出てきた数値を検算できるようにするためのツールです。

名前は、ロボットを台ごと傾けて倒れる角度を測るチルトテーブル試験と、ことわざ「転ばぬ先の杖」から取りました。数値を信じる前に確かめる、という意味です。

## 何ができるか
*What it does*

| 機能 | 内容 |
|---|---|
| パラメトリック生成 | YAML の spec（ホイールベース、トレッド、車高、質量、アーム長など）から MJCF と STL を生成します。シャーシは、CAD の出力と同じ非凸のトレイ形状のメッシュです。 |
| 物理テスト（MuJoCo） | チルトテーブルでの転倒角（4 方向）、アーム先端の位置、保持トルク、ブレーキ中の荷重移動、非常停止時の後輪の浮きとスキッドを測ります。 |
| 解析解との照合 | `atan(d/h)`、順運動学、`Σ m·g·r`、モーメントのつり合いと並べ、誤差と許容値で合否を判定します。 |
| 静的監査 | 単位（mm と m）、既定の密度、メッシュ慣性の `legacy`、初期姿勢での干渉、度とラジアンの取り違えを調べます。spec を渡すと、質量・重心・関節軸・可動範囲が spec とずれていないかも調べます。 |
| レポート | 結果を 1 枚の HTML と JSON にまとめ、設計案に順位を付けます（[サンプル](docs/report.html)）。 |
| Claude Code スキル | [`.claude/skills/korobanu/SKILL.md`](.claude/skills/korobanu/SKILL.md) です。エージェントが CLI を正しく使い、解析値・シミュレーション値・誤差をセットで報告するように指示しています。 |

![レポートの画面](docs/shots/report.png)

既存の MuJoCo MCP やエージェントスキル（DeepMind 公式スキル、mujoco-mcp-server など）が受け持つのは、シミュレーションを回して数値を出すところまでです。korobanu は、その数値が正しいかを確かめるところだけを受け持ちます。

## 測定結果
*Measured results*

実機や実際の CAD データは使わず、寸法の分かっている合成シャーシ 24 案（ホイールベース 3 × 車高 2 × アーム長 2 × ペイロード 2）で測りました。この README では、これを代役テストと呼びます。合格ラインは事前に決めた値です。詳しい結果と、途中で失敗して直した点は [docs/EVALUATION.md](docs/EVALUATION.md) に書いています。

| 基準 | 合格ライン | 測定値 |
|---|---|---|
| 転倒角（96 角度） vs `atan(d/h)` | ≤ 1° | 最大 **0.11°** |
| アーム先端位置 | ≤ 1 mm | 最大 1e-13 mm |
| 保持トルク vs `Σ m·g·r` | ≤ 2 % | 最大 **0.003 %** |
| 質量 vs spec | ≤ 1 % | 最大 1e-14 % |
| 仕込んだ不具合 6 種の検出 | 全数 | **6/6** |
| 不具合のない 24 案での誤検出 | 0 | **0** |
| 24 案の生成 + 試験 + 監査 | < 60 s | **約 22 s**（ノート PC、シングルプロセス） |
| 再現性 | 2 回で同一 | ビット単位で一致 |
| Claude Code に普通の言葉で 3 つ依頼（スキル経由） | 正解表どおり | **3/3**（1 回目は改善案に未確認の数値が混ざったため、スキルの規則を直して測り直し） |

途中で見つかったことを 1 つ挙げます。MuJoCo の既定の摩擦モデル（pyramidal cone）のままだと、傾斜中に荷重の軽い車輪がクリープしてロボットがヨー回転し、横方向の転倒角が 1.5〜1.8° 大きく出ていました。解析解と比べたことでこのずれに気づき、elliptic cone と `impratio` で解消しています。シミュレーションの数値をそのまま信じてはいけない、という実例になりました。

## 使い方
*Quick start*

```bash
git clone https://github.com/yukijames25/korobanu && cd korobanu
python -m venv .venv
.venv\Scripts\activate          # macOS/Linux: source .venv/bin/activate
pip install -e ".[dev]"

# 1 案を試験（MJCF を生成し、MuJoCo で試験し、解析解と照合）
korobanu test examples/my_robot.yaml

# CAD などから書き出した MJCF を監査（spec を渡すと質量・軸・可動範囲も照合）
korobanu audit path/to/model.xml --spec examples/my_robot.yaml

# 24 案をまとめて評価し、HTML レポートを出力
korobanu sweep examples/variants -o build/sweep --fixtures tests/fixtures/defects

# 代役テスト一式（正解値との照合・不具合フィクスチャ・速度・再現性）
python tests/run_eval.py
pytest -q
```

以前の名前の `mjcheck` コマンドも、同じ動作の別名として残しています。

`korobanu test` の出力例（抜粋）:

```
  [ok  ] verify  Tip-over angle, forward        analytic 35.373  sim 35.392  err 0.0194 deg (tol 1.0)
  [ok  ] verify  Holding torque, shoulder       analytic 1.356   sim 1.356   err 0.0000 rel (tol 0.02)
  [ok  ] predict E-stop deceleration (lock-up)  analytic 3.725   sim 3.595   err 0.0348 rel (tol 0.1)
  [FAIL] design  Shoulder holding torque <= 1.2 N m               sim 1.356
  verified=True  design_ok=False  audit_clean=True
```

`verified` は「モデルが spec どおりに作られているか」、`design_ok` は「その設計が要求仕様を満たすか」を表します。この 2 つは分けて判定します。

## 構成
*Layout*

```
src/korobanu/  spec.py  analytic.py  generate.py  simtests.py  audit.py  verify.py  report.py  cli.py
tests/         reference_calc.py（korobanu を使わずに正解値を計算する独立の実装）  answer_keys.json
               fixtures/defects/（仕込んだ不具合 6 種）  make_fixtures.py  run_eval.py  test_quick.py
               standin/answer_key.md（Claude Code に頼む代役テストの正解表）
examples/      my_robot.yaml  variants/（24 案）
docs/          EVALUATION.md  report.html  eval_results.json  shots/
assets/        hero.html（hero.png の元）
```

## 限界
*Limitations*

- 対象のトポロジーは 1 種類です（トレイ + 球車輪 4 個 + 2 リンク平面アーム）。監査は任意の MJCF に使えますが、物理テストは命名規約に合ったモデルでしか動きません。
- 非常停止の予測は準静的な近似です。シミュレーションとの差（2.5〜7.5 %）は誤差としてではなく、過渡現象やスキッドの影響として表示します。
- 実機の CAD データ（Fusion 360 の質量特性）との照合はしていません。検証に使ったのは合成データだけです。

## 技術
*Tech*

Python 3.10+、MuJoCo 4.0.1（`MjSpec` による監査、`mj_contactForce` による接触力、elliptic friction cone）、NumPy、PyYAML、pytest を使っています。完全にオフラインで動き、テレメトリはありません。

## License

MIT
