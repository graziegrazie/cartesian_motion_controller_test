# Provenance / 復元の出典

- 2026-11-03頃に使用・作成された `panda_fzi_motion` 一式から、閲覧可能な保存済みファイル本文を基に再構成。
- 原文本文を保持: `launch/panda_fzi_motion.launch` (`panda_fzi_motion.launch`)
- 原文本文を保持: `config/panda_cartesian_motion.yaml` (`panda_cartesian_motion.yaml`)
- 原文本文を保持: `rviz/panda_fzi_motion.rviz` (`panda_fzi_motion.rviz`)
- 原文本文を保持: `archive/panda_controllers_variant_a.yaml` (原題: `panda_controllers(1).yaml`)
- 原文本文を保持: `archive/panda_controllers_variant_b.yaml` (原題: `panda_controllers.yaml`)
- 新規作成: `package.xml`, `CMakeLists.txt`, `README.md`, `PROVENANCE.md`

注: 以前の`panda_fzi_motion.zip`アーカイブのバイト単位の復元ではありません。保存されたテキストからファイル構成を復元したものです。ゲイン等の実機使用時の最終版を断定するものではありません。

## 2026-11-28 統合版

- ベース: 今回添付された `cartesian_motion_controller_test.zip`。ディレクトリ名およびROSパッケージ名 `panda_fzi_motion` を維持。
- 原本のまま: `config/panda_cartesian_motion.yaml`, `rviz/panda_fzi_motion.rviz`, `archive/` 内の2ファイル。
- 更新: `launch/panda_fzi_motion.launch` に停止状態でFJTをロードするspawner、`CMakeLists.txt` にPythonインストール、`package.xml` に依存・version、`README.md` に統合手順。
- 前回の `panda_fzi_motion_csv_addon_v2.zip` から6ファイルを統合。PythonのFJT開始手順を既存bringupに整合させ、未使用arm_id引数を削除。
- FJT設定はインストール済みfranka_controlの標準設定を再利用する。参考: https://github.com/frankarobotics/franka_ros/issues/286 （標準launchと設定の掲載例。実機のインストール済みバージョンは未確認）。
- 実CSV・元のmove_to_start.pyは未添付のため、前回の実装・設定を継承。実機試験は未実施。
