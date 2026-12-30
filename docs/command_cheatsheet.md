# command_cheatsheet.md

workdir: `D:\GitHub\wire`

## Core test

```cmd
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe" -S . -B build-vs18-coretests -G "Visual Studio 18 2026" -A x64 -DWIRE_BUILD_VIEWER=OFF
"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe" --build build-vs18-coretests --config Debug --target wire_core_tests
build-vs18-coretests\domains\wire\Debug\wire_core_tests.exe
```

## Road test

`build-vs18-coretests`を「Core test」の手順でconfigureした後、PowerShellで実行する。道路、地面、道端のテストをまとめて並列に走らせる。最適化した版は、`Debug`の約5倍の速さで終わる。デバッガで追うときだけ`Debug`を使う。

```powershell
$cmake = 'C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe'
& $cmake --build build-vs18-coretests --config RelWithDebInfo --target road_tests road_architecture_contract_tests terrain_tests roadside_tests --parallel 8
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
$bin = Join-Path $PWD 'build-vs18-coretests\domains'
$jobs = @(
  15..0 | ForEach-Object { , @("$bin\road\RelWithDebInfo\road_architecture_contract_tests.exe", "$_", '16') }
  0..7 | ForEach-Object { , @("$bin\road\RelWithDebInfo\road_tests.exe", "$_", '8') }
  , @("$bin\terrain\RelWithDebInfo\terrain_tests.exe")
  , @("$bin\roadside\RelWithDebInfo\roadside_tests.exe")
)
$jobs | ForEach-Object -ThrottleLimit 8 -Parallel {
  $exe, $rest = $_
  $out = & $exe @rest
  "exit $LASTEXITCODE  $(Split-Path $exe -Leaf) $rest"
  $out | Select-String -Context 0, 1 '\[FAIL\]'
}
```

全部の行が`exit 0`なら合格。wireに影響しない変更では`wire_core_tests`を省ける。

## Viewer

Viewerが依存するライブラリのsource treeがローカルにない場合は、次のcommandで取得する。

```cmd
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe" -S . -B build-vs18-viewer-fetch -G "Visual Studio 18 2026" -A x64 -DWIRE_BUILD_VIEWER=ON -DWIRE_VIEWER_FETCH_DEPS=ON
"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe" --build build-vs18-viewer-fetch --config Debug --target wire_viewer
build-vs18-viewer-fetch\viewer\Debug\wire_viewer.exe
```

`build-viewer\_deps\raylib-src`、`build-viewer\_deps\imgui-src`、`build-viewer\_deps\rlimgui-src`がすでにある場合は、`WIRE_VIEWER_FETCH_DEPS=OFF`を指定してローカルのsourceディレクトリを使える。

## 注意事項

- Coreのbuildとテストでは`Ninja`は不要。WASMのbuildは、Visual Studioに付属する`Ninja`を使う。
- 最初に`Developer Command Prompt`または`Developer PowerShell for VS`を開いた場合、`vcvars64.bat`は不要。
- 通常のPowerShellを使う場合は、初期化した同じシェル内でbuildと実行を行うか、`cmd.exe /c`で囲む。
- `wire_core_tests`のbuild時には、arch lintとtest-family lintのターゲットも実行される。

## lint

```cmd
python tools\harness\test_architecture_lint.py
python tools\harness\test_architecture_observation.py
python tools\test_arch_lint.py
python tools\arch_lint.py
python tools\road_arch_lint.py
python tools\test_family_lint.py
git diff --check
```

## Architecture observation

`graph`は既定で製品コードを対象とする。`--scope tests`または`--scope tools`を指定すると、それぞれテストやtoolを対象にできる。DSM、co-change、hotspotの数値は、レビューの判断材料として使う。品質の合否判定には使わない。

Reflexionのdivergence判定は既存arch lintを再利用する。

```cmd
python tools\architecture_observation.py graph --format markdown
python tools\architecture_observation.py graph --scope tests --format markdown
python tools\architecture_observation.py reflexion --base <task-start-sha> --format markdown
python tools\architecture_observation.py delta --base <task-start-sha> --format markdown
python tools\architecture_observation.py history --recent-days 180 --format markdown
python tools\architecture_observation.py hotspot --format markdown
```

`reflexion`では、許可された依存関係を全て網羅するgraphを仮定しない。既存の必須・禁止契約、既存lintの結果、モデル化されていない関係を分けて表示する。`delta`では、自動で確定できる構造上の事実と、人によるレビューが必要な候補を分ける。pathやtokenから意味論の変更を断定しない。

`history`はfirst-parent chain上で各commitをfirst parentとの差分として一度だけ数える。大量変更を含む場合と除く場合を、inclusive/exclusiveとして表示する。

## clang-tidy

`compile_commands.json`を出力できるgeneratorでconfigureした後、補助ターゲットを実行する。

```cmd
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
cmake -S . -B build-clang-tidy -G Ninja -DWIRE_BUILD_VIEWER=OFF -DWIRE_ENABLE_PCH=OFF -DWIRE_ENABLE_FORMAT_TARGETS=OFF -DWIRE_ENABLE_UML_TARGETS=OFF
cmake --build build-clang-tidy --target tidy-check
```

調整中に小さなディレクトリ配下だけを検査する場合は、次のcommandを使う。

```cmd
python tools\clang_tidy_check.py --build-dir build-clang-tidy --path domains/wire/src/state
```

## clang-uml

```cmd
powershell -NoProfile -ExecutionPolicy Bypass -File tools\prepare_clang_uml_compile_db.ps1 -WorkspaceRoot .
"C:\Program Files\clang-uml\bin\clang-uml.exe" -c .clang-uml -l
"C:\Program Files\clang-uml\bin\clang-uml.exe" -c .clang-uml -n core_packages -g plantuml -p
```

## Web viewer WASM

`emcc` / `emcmake`がPATHにあるEmscriptenのシェルで実行する。

```powershell
Set-Location web
npm install
npm run wasm:build
npm test
npm run build
```

WASMが最新なら、型の検査と分割したテストを同時に走らせる方が速い。

```powershell
npm run check
1..3 | ForEach-Object -Parallel { npx vitest run "--shard=$_/3" }
```

`npm test`はWASMの成果物を用意してから実行し、結果を報告する際はskipが0であることを確認する。

`wasm:build`は公開用で、リンク時の最適化に90秒ほどかかる。開発サーバーは、それを省いた`scripts\wasm-build.cmd quick`を使う。実行の速さはほとんど変わらない。

WASMだけを個別に再構築する場合は、次のcommandを使う。

```powershell
Set-Location web
npm run wasm:build
```

開発サーバーは次のcommandで起動する。

```powershell
Set-Location web
npm run dev
```

`npm run dev`は起動時にCore/road/WASM bindingのsource fingerprintを確認する。生成済みWASMが同じsourceに対応していれば、そのまま起動する。古い場合だけ、一度自動でbuildする。起動中もCore/road/WASM bindingの変更を監視し、source fingerprintが変わった場合はWASMを自動でbuildしてブラウザを完全に再読み込みする。

Git commit、文書、テスト、Web UIだけの変更では、WASMを再buildしない。

`localhost`はIPv4とIPv6の2つのアドレスを指し、片方だけで待つと、ブラウザが接続のたびに0.2秒ほど待つことがある。開発サーバーは両方で待つ。

PowerShellの窓で文字を選択すると、窓が出力を止め、開発サーバーも応答しなくなることがある。その窓でEscを押すと続きが動く。
