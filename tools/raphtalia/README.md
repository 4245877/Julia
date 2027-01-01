# Диагностика и упаковка Raphtalia

Рабочий editable источник — `assets/models/Raphtalia_prepared.blend`;
приложение загружает соседний FBX и `assets/textures/raphtalia`.
Исходные модели и backups сохранены. Происхождение текстур и правок рига:
`assets/metadata/raphtalia`. Старые сценарии одноразового ремонта и evidence
доступны в истории Git; текущий runtime от них не зависит.

Подробная версия хранится отдельно в `F:\Work\Raphtalia Model`
(`Raphtalia_v9.blend` и `Raphtalia_v9.fbx`). В FBX встроены изображения.
Сценарии упаковки и восстановления карт относятся к Original.
[Запуск двух версий](../../docs/desktop.md) и [аудит совместимости](../../docs/maintenance_audit.md).

## Read-only аудит

В Visual Studio Developer PowerShell после конфигурации Release:

```powershell
cmake --build --preset build-release --target julia_assimp_audit julia_assimp_morph_audit julia_gpu_pose_audit
.\build\vs-release\tools\julia_assimp_audit.exe assets/models/Raphtalia_prepared.fbx build/diagnostics/model/assimp.json
.\build\vs-release\tools\julia_assimp_morph_audit.exe assets/models/Raphtalia_prepared.fbx build/diagnostics/model/morph.json
.\build\vs-release\tools\julia_gpu_pose_audit.exe assets/models/Raphtalia_prepared.fbx assets build/diagnostics/model/gpu
```

Цели исключены из обычной сборки. Используются общие CMake/vcpkg-зависимости;
привязки к конкретной версии Visual Studio нет. GPU-аудитор сэмплирует клипы
независимо от desktop и принимает необязательный четвёртый аргумент с CSV
выбранных blink-сэмплов. Аудиторы читают модель и создают только указанные outputs.

`fbx_audit.py input.fbx --output build/diagnostics/model/raw.json` анализирует
бинарный FBX без Blender; нужны Python, NumPy и SciPy. Для проверки основной
интеграции используйте CTest или `--verify-animations` / `--verify-eyes`,
описанные в [desktop.md](../../docs/desktop.md).

Для проверки следующего экспорта v9 после сборки аудиторов используйте отдельный каталог.
`julia_gpu_pose_audit` рассчитан на узлы и клипы Original. Для v9 используйте
`--verify-detailed` и сравните нулевую позу с Blender.

```powershell
$model = 'F:\Work\Raphtalia Model\Raphtalia_v9.fbx'
$dir = 'build/diagnostics/v9-' + (Get-Date -Format yyyyMMdd-HHmmss)
python -B tools/raphtalia/fbx_audit.py $model --output "$dir/raw.json"
.\build\vs-release\tools\julia_assimp_audit.exe $model "$dir/assimp.json"
.\build\vs-release\tools\julia_assimp_morph_audit.exe $model "$dir/morph.json"
.\julia_desktop\julia_desktop.exe --verify-detailed
```

## Экспорт из Blender

`export_fbx.py` повторяет поставляемый экспорт Original. Сцена не сохраняется,
эталонный FBX только читается.

```powershell
$blender = 'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe'
& $blender --background --factory-startup --python tools/raphtalia/export_fbx.py -- <копия.blend> <результат.fbx> assets/models/Raphtalia_prepared.fbx
```

Проверено в Blender 5.3.1 на неизменённой копии: совпали отпечаток рига, вершины,
нормали, UV, веса и клипы. Результат обычного экспорта Blender 5.x Julia отклоняет:
корневые объекты сортируются по имени, меняется порядок узлов и отпечаток.
Рядом с каталогом результата нужен `../textures/raphtalia`.

Пересчёт нормалей и скрытие перчаток включаются только для штатного пути
`assets/models/Raphtalia_prepared.fbx`. Тот же файл в другом месте выглядит иначе,
хотя отпечаток совпадает. V9 экспортируется штатным оператором Blender
(-Z вперёд, Y вверх, без анимации, текстуры встроены) без отличий в данных.

## Detailed 2А

[Методика, ограничения и результаты](../../docs/detailed_2a.md). Для продолжения
ручной работы откройте `deliverables/Detailed-2A/Detailed_2A.blend`.
Команды ниже воспроизводят исходный вариант 2А в новом каталоге. Используйте
Developer PowerShell x64 в корне проекта с настроенным пресетом Release.
Проверено с Blender 5.3.1, Python 3.11 x64, NumPy 2.4.6, SciPy 1.17.1 и Pillow 12.3.
Сценарий подготовки вызывает внешний Python для разреженного решателя.
Для иллюстраций используются системные шрифты Segoe UI и Segoe UI Bold.

```powershell
$src = 'F:\Work\Raphtalia Model\Raphtalia_v9.blend'
$blender = 'C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe'
$py = (Get-Command python).Source
$dir = 'tools/raphtalia/detailed_2a'
$out = 'build/2a-' + (Get-Date -Format yyyyMMdd-HHmmss)
$flags = @('-b','--factory-startup','-noaudio','--disable-autoexec','--python-exit-code','1')
& $blender @flags -P "$dir/scene.py" -- build $src $out $py
if ($LASTEXITCODE) { throw 'Blender' }
$blend = "$out/Detailed_2A.blend"
$fbx = "$out/Detailed_2A.fbx"
cmake --build --preset build-release --target julia_detailed_2a julia_assimp_audit julia_assimp_morph_audit
if ($LASTEXITCODE) { throw 'Build' }
$tools = 'build/vs-release/tools'
& "$tools/julia_assimp_audit.exe" $fbx "$out/assimp.json"
& "$tools/julia_assimp_morph_audit.exe" $fbx "$out/morph.json"
& "$tools/julia_detailed_2a.exe" $fbx "$out/julia"
if ($LASTEXITCODE) { throw '2A' }
```

Для проверки уже готового файла достаточно собрать цель и вызвать её с путём к FBX.

```powershell
cmake --build --preset build-release --target julia_detailed_2a
.\build\vs-release\tools\julia_detailed_2a.exe deliverables/Detailed-2A/Detailed_2A.fbx build/verify-2a/julia
```

Для [проверки рук 2В](../../docs/detailed_2v.md) тот же стенд принимает
`--reach`. В новом каталоге он сохраняет `reach.csv` с результатами по
фактической FK и `motion.csv` с углами на каждом такте. Отдельный запуск
с `--samples` воспроизводит 75 контрольных состояний 2Б.

```powershell
$out = Join-Path $env:TEMP ("Julia-2V-" + [guid]::NewGuid().ToString("N"))
$exe = ".\build\vs-release\tools\julia_detailed_2a.exe"
foreach ($id in 'B','A') {
    $fbx = "deliverables/Detailed-2$id/Detailed_2$id.fbx"
    & $exe $fbx "$out/$id/reach" --reach
    if ($LASTEXITCODE) { throw "Reach 2$id" }
    & $exe $fbx "$out/$id/julia" --samples
    if ($LASTEXITCODE) { throw "Samples 2$id" }
}
```

Сценарий `build` сверяет SHA-256 v9, сохраняет копию, повторно читает её и
экспортирует только арматуру и десять мешей. Для экспорта отредактированной
копии укажите её в `$blend`. Режим `export` читает рабочий файл и не сохраняет
изменений в сцене. Оба режима отклоняют перезапись FBX. Команда повторного экспорта
для проверки воспроизводимости использует переменные из первого блока.

```powershell
& $blender @flags -P "$dir/scene.py" -- export $blend "$out/repeat"
& "$tools/julia_detailed_2a.exe" "$out/repeat/Detailed_2A.fbx" "$out/repeat/julia"
```

Отпечаток проверяется в `BodyRigBinding`. При несовпадении проверьте различия
в выводе Assimp по индексам, родителям, матрицам, привязкам и единицам.
Сверьте центры с измерениями сцены и повторите экспорт. Хеш файла FBX
может меняться из-за метаданных. Изменение одних весов тоже требует повторить
испытания, даже при совпадающем отпечатке.

### Сравнительные виды

Сначала выполните первый блок. Исходник, кадры Blender и матрицы Julia
отрисовываются отдельными запусками. В режиме `fk` сценарий отключает
анимацию и локальные ограничения, применяет дельты из соседнего каталога
`julia` и сверяет полученные матрицы. Аргумент вида задаёт имя, кадр, азимут
и при необходимости центр и высоту области в метрах. Cycles использует
OptiX при наличии, иначе CPU.

```powershell
$env:OPTIX_CACHE_PATH = (Resolve-Path $out).Path
$base = @(
    'bind,1,0','front,2,0','side,2,90'
    'back,2,180','quarter,2,-37','author,3,70'
    'fingers,4,0,0,0,.91,1.05','heel,5,90,0,-.05,.15,.52','fingerBase,2,0,0,0,.91,1.05'
    'authorFront,3,0'
)
$fk = @(
    'look,fk,0,0,0,1.364,.74','torso,fk,0','forward,fk,62,0,0,.9,1.97'
    'lateral,fk,0,0,0,.82,2.12','elbows,fk,-52','extend,fk,-30'
    'roll,fk,0,0,0,.93,1.12','reverse,fk,0,0,0,.93,1.12','wrist,fk,0,0,0,.93,1.12'
    'legL,fk,47','legR,fk,-47','step,fk,88'
    'shiftL,fk,0','shiftR,fk,0','idle,fk,0'
    'ready,fk,0','reach,fk,30','upper,fk,0'
    'relaxed,fk,0','resumed,fk,0'
)
& $blender @flags $src -P "$dir/views.py" -- "$out/views" 1350 'source,1,70'
& $blender @flags $blend -P "$dir/views.py" -- "$out/views" 1350 @base
& $blender @flags $blend -P "$dir/views.py" -- "$out/views" 990 @fk
& $py -B "$dir/report.py" "$out/views" $out
```

В `$out` остаются сцена, FBX, таблица, два листа и автономная галерея.
Подкаталоги с матрицами и отдельными видами нужны только для сборки галереи.

## Упаковка и восстановление текстур

```powershell
python tools/raphtalia/package_textured.py
.\tools\clean.ps1
```

Упаковка использует Python standard library, создаёт
`build/packages/Raphtalia_textured_4K.zip` и проверяет CRC/SHA256 каждого ресурса.
В архив входят актуальные FBX, BLEND, карты, сведения об авторстве и manifest;
исторические отчёты и диагностические кадры не требуются.

`restore_reference_textures.py` — явно запускаемое восстановление цветовых PNG
по сохранённому манифесту источника. Требуются requests, NumPy, Pillow и сеть;
сценарий **перезаписывает** `assets/textures/raphtalia`. Промежуточные загрузки
и отчёт остаются в `build/diagnostics/texturing`. Для обычной сборки,
тестирования и запуска этот сценарий и Blender не нужны. Перед правками рига
работайте с копией BLEND и сохраняйте оригиналы.
