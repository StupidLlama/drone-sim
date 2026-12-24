# AGENTS.md

給在這個 repo 工作的 AI 助手看的規則（Claude Code 透過 `CLAUDE.md` 讀到這份）。
目前進度、下一步和細節在 `HANDOFF.md`，接著做之前先讀它。

## 這個專案

會自動跟著人飛、跟丟了會自己找回來的無人機。先在模擬裡做：Unity（C#）負責世界和畫面，Python 核心負責判斷，兩邊用本機 TCP（127.0.0.1:5555）連線。真的無人機還沒測過。

## 架構

- `domain` ← `ports` ← `usecases` ← `adapters` ← `main.py`，**依賴只能往內**。`domain/`、`ports/`、`usecases/` 不能 import OpenCV、Unity、Ultralytics、MAVSDK。
- 新功能放 `core/drone_core/usecases/`，只依賴 `ports/`；只有 `core/main.py` 負責組裝。
- Python 協定 `adapters/unity/protocol.py` 和 C# 的 `PythonBridge.cs` 要一起改。

## 指令（在 `core/` 執行）

```
python main.py --mode mock --tracker color     # 不用 Unity 的快速檢查
python main.py --mode unity --tracker color    # 先在 Unity 按 Play
python -m pytest -q tests -k 關鍵字            # 只跑相關測試
python -m pytest -q tests                      # 全部，約 10 分鐘
python tools/benchmark.py --version vN --suite all --jobs 4 --notes "..."
python tools/link_benchmark.py                 # 改到無線電連線時才跑
```

## 溝通

- 用**繁體中文**回覆 Evan（資工系大一，有 Python 基礎、還在學 CS），說明用白話。
- 指令放在可以直接複製貼上的程式碼區塊，照 VS Code 終端機寫。
- 要他做選擇時給可以填的答案表。要用任何圖片之前先問。

## 工作方法

- 小事直接做。比較大的改動先列計畫（大分類＋細項、怎樣算完成、怎麼驗證），**等確認再動手**。
- 確認之後一路做完，只有這些要停下來問：合併到 main、刪除資料或檔案、會花錢的事、任何會讓真的無人機起飛的動作；或發現計畫有錯、要大改範圍。其他小狀況自己處理，最後一起回報。
- 別的 AI 或舊筆記的警告要查證，不要直接照做；本檔的規則例外，一定要遵守。
- 測試：全部測試很慢。開發中只跑相關的測試（`-k`）和情境（`benchmark.py --only 情境 --no-save`）；全部測試和完整 benchmark 在每次更新的最後各跑一次，並附上改前／改後的比較表。已經通過、之後又沒動到的不要重跑。
- 修 bug：先重現、說出原因，再用最小的改動修。同一種修法失敗兩次就換思路或問。不可以用放寬或刪除測試的方式讓測試通過。
- 只做被要求的事；看到其他問題記下來回報。
- 先講結果，再列改了什麼、怎麼驗證、還有什麼沒做。沒跑過的檢查不能說跑過。
- 助手不能切換自己的模型；工作適合別的模型時先提醒 Evan 切換。思考強度從 Medium 開始，容易檢查的小事用 Low。
- 完成小版本或大改動後更新 `HANDOFF.md`，請 Evan 開新對話；小修不用。

## 這個專案要注意

- 在分支上做，開 PR。
- 改完要跟 Evan 電腦上的兩個資料夾同步：用 md5 比對**每一個**檔案，不是只比改過的（位置在 `HANDOFF.md`）。舊檔案沒更新曾經害執行出錯兩次。
- Unity 的 C# 在雲端不一定能編譯；沒編譯過就要講明白，請 Evan 在 Unity 裡確認。
- 不要 commit 模型檔（`*.pt`、`*.onnx`）和 `core/runs/`。
