#!/usr/bin/env python3
"""Writes the README's translations (docs/readme/README.<lang>.md) and the picture gallery
shared by them and README.md (between its "gallery" markers), so that every language shows
the same pictures in the same order.

    python3 scripts/readme_i18n.py           # write
    python3 scripts/readme_i18n.py --check   # exit 1 if a file is not up to date

The English README.md is written by hand; change the translations here, with it. The
pictures are made by scripts/site_images.py (site/src/assets/img/en) and
scripts/readme_images.py (docs/images).
"""
import os
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
OUT = os.path.join(ROOT, "docs", "readme")

# (code, file suffix, name in its own language)
LANGS = [
    ("en", None, "English"),
    ("tr", "tr", "Türkçe"),
    ("zh", "zh-CN", "简体中文"),
    ("ja", "ja", "日本語"),
    ("ko", "ko", "한국어"),
    ("de", "de", "Deutsch"),
    ("fr", "fr", "Français"),
    ("es", "es", "Español"),
    ("pt", "pt-BR", "Português"),
    ("ru", "ru", "Русский"),
    ("it", "it", "Italiano"),
]

# The gallery: (picture under the repository root, caption by language). Two per row.
GALLERY = [
    ("site/src/assets/img/en/g-part.webp", {
        "en": "A part with its editable history", "tr": "Düzenlenebilir geçmişiyle bir parça",
        "zh": "带可编辑历史的零件", "ja": "編集できる履歴を持つ部品", "ko": "편집 가능한 히스토리가 있는 부품",
        "de": "Ein Teil mit bearbeitbarer Historie", "fr": "Une pièce et son historique modifiable",
        "es": "Una pieza con su historial editable", "pt": "Uma peça com seu histórico editável",
        "ru": "Деталь с редактируемой историей", "it": "Un pezzo con la sua cronologia modificabile"}),
    ("site/src/assets/img/en/g-assembly.webp", {
        "en": "An assembly held by mates", "tr": "Bağlantılarla tutulan bir montaj",
        "zh": "由配合约束的装配体", "ja": "合致で組まれたアセンブリ", "ko": "메이트로 구속된 어셈블리",
        "de": "Eine Baugruppe mit Verknüpfungen", "fr": "Un assemblage tenu par des contraintes",
        "es": "Un ensamblaje sujeto por relaciones", "pt": "Uma montagem presa por restrições",
        "ru": "Сборка на сопряжениях", "it": "Un assieme tenuto da vincoli"}),
    ("site/src/assets/img/en/g-drawing.webp", {
        "en": "A technical drawing with a section", "tr": "Kesitli bir teknik resim",
        "zh": "带剖视图的工程图", "ja": "断面図付きの図面", "ko": "단면도가 있는 도면",
        "de": "Eine technische Zeichnung mit Schnitt", "fr": "Un dessin technique avec une coupe",
        "es": "Un plano técnico con un corte", "pt": "Um desenho técnico com corte",
        "ru": "Чертёж с разрезом", "it": "Un disegno tecnico con una sezione"}),
    ("site/src/assets/img/en/g-cam.webp", {
        "en": "Roughing toolpaths on a part", "tr": "Bir parça üzerinde kaba işleme takım yolları",
        "zh": "零件上的粗加工刀路", "ja": "部品の荒加工ツールパス", "ko": "부품의 황삭 공구 경로",
        "de": "Schruppbahnen an einem Teil", "fr": "Parcours d'ébauche sur une pièce",
        "es": "Trayectorias de desbaste sobre una pieza", "pt": "Percursos de desbaste numa peça",
        "ru": "Траектории черновой обработки", "it": "Percorsi di sgrossatura su un pezzo"}),
    ("site/src/assets/img/en/g-fea.webp", {
        "en": "The strength of a shaft under its loads", "tr": "Yükleri altında bir milin dayanımı",
        "zh": "轴在载荷下的强度", "ja": "荷重を受ける軸の強度", "ko": "하중을 받는 축의 강도",
        "de": "Die Festigkeit einer Welle unter Last", "fr": "La résistance d'un arbre sous charge",
        "es": "La resistencia de un eje bajo carga", "pt": "A resistência de um eixo sob carga",
        "ru": "Прочность вала под нагрузкой", "it": "La resistenza di un albero sotto carico"}),
    ("site/src/assets/img/en/g-light.webp", {
        "en": "The light theme", "tr": "Açık tema",
        "zh": "浅色主题", "ja": "ライトテーマ", "ko": "라이트 테마",
        "de": "Das helle Design", "fr": "Le thème clair",
        "es": "El tema claro", "pt": "O tema claro",
        "ru": "Светлая тема", "it": "Il tema chiaro"}),
]

TUTORIALS = [
    ("site/src/assets/img/en/t-sketch.webp", {
        "en": "1. Sketch with constraints", "tr": "1. Kısıtlarla eskiz",
        "zh": "1. 带约束的草图", "ja": "1. 拘束付きスケッチ", "ko": "1. 구속 조건 스케치",
        "de": "1. Skizzieren mit Bedingungen", "fr": "1. Esquisse contrainte",
        "es": "1. Croquis con restricciones", "pt": "1. Esboço com restrições",
        "ru": "1. Эскиз с ограничениями", "it": "1. Schizzo con vincoli"}),
    ("site/src/assets/img/en/t-plate.webp", {
        "en": "2. Your first part", "tr": "2. İlk parçan",
        "zh": "2. 第一个零件", "ja": "2. 最初の部品", "ko": "2. 첫 번째 부품",
        "de": "2. Ihr erstes Teil", "fr": "2. Votre première pièce",
        "es": "2. Tu primera pieza", "pt": "2. Sua primeira peça",
        "ru": "2. Первая деталь", "it": "2. Il tuo primo pezzo"}),
    ("site/src/assets/img/en/t-sim.webp", {
        "en": "3. Toolpaths, simulated", "tr": "3. Takım yolu simülasyonu",
        "zh": "3. 刀路仿真", "ja": "3. ツールパスのシミュレーション", "ko": "3. 공구 경로 시뮬레이션",
        "de": "3. Werkzeugbahnen simuliert", "fr": "3. Parcours simulés",
        "es": "3. Trayectorias simuladas", "pt": "3. Percursos simulados",
        "ru": "3. Симуляция траекторий", "it": "3. Percorsi simulati"}),
]

T = {}

T["tr"] = dict(
    tagline="Tek küçük indirmede tam hassas CAD.",
    lead="Kendi NURBS çekirdeği üzerinde, Rust ile yazılmış parametrik bir 3B CAD programı:<br>"
         "eskiz, katı, yuvarlatma, montaj, teknik resim, CNC ve analiz — Windows, macOS ve Linux'ta, Türkçe ve İngilizce.",
    hero_alt="Nurbix'te 68 parçalı bir dişli redüktör",
    why="Neden Nurbix",
    why_items=[
        "**Tam hassas katılar.** Boolean, yuvarlatma, pah ve kabuk işlemleri yüzeyleri tam (düzlem, silindir, koni, küre, torus ve NURBS) tutar; STEP'e verdiğiniz üçgenler değil gerçek geometridir.",
        "**Hepsi tek programda.** Kısıtlı eskizler, düzenlenebilir geçmişli parametrik özellikler, bağlantılı montajlar, teknik resimler, G-kodlu CAM ve sonlu elemanlar analizi.",
        "**Size gönderilen dosyaları açar.** PMI'lı STEP, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ ve 3MF.",
        "**Küçük ve gizliliğe saygılı.** Birkaç on MB'lık tek indirme; hesap, lisans sunucusu, telemetri yok. Çevrimdışı çalışır.",
        "**Betiklenebilir.** Komut satırı, Python modülü ve yapay zekâ asistanları için bir MCP sunucusu.",
    ],
    gallery="Kısa bir tur",
    more="Daha fazlası",
    learn="Birkaç dakikada öğrenin",
    learn_text="Programın içindeki **dersler** (Yardım ▸ Dersler) hangi düğmeye basılacağını adım adım gösterir. [Eğitimler](../tutorials/tr.md) boş bir pencereden bitmiş bir parçaya, teknik resme ve G-koduna götürür; gerisi [kullanım kılavuzunda](../guide/tr.md), ayrıntılı teknik başvuru (İngilizce) [MANUAL.md](../MANUAL.md) belgesinde.",
    features="Özellikler",
    feature_items=[
        "**Eskiz:** her düzlemde ya da düz yüzeyde kısıtlı 2B eskizler — çizgi, dikdörtgen, daire, yay, çokgen, kanal, spline, elips, TrueType/OpenType yazı, kırpma; 23 kısıt türü ve düzenlenebilir ölçüler.",
        "**Katılar:** ekstrüzyon (eğimli), döndürme, loft (daralma, burulma), yol boyunca süpürme, boru, helis (yay, diş), kabuk; yüzey üzerindeki eskizler cep açar ya da çıkıntı ekler.",
        "**Eğriler ve yüzeyler:** uzayda spline'lar, gövdeye izdüşürülen eğriler, kesişimler; eğrilerden yüzeyler, doldurma, G2 ya da G3 sürekli geçişler, kontrol noktalarıyla biçimlendirme, tam kesim, dikme ve onarma.",
        "**Değiştirme:** tam hassas birleştirme, çıkarma ve kesişim; yuvarlatma ve pah (aynı anda birçok kenar, değişken yarıçap, teğet zincirler, eğriliği sürekli G2), köşe geçişleri, delikler, çoğaltma, aynalama; başarısız özellikler nedenini söyler.",
        "**Montaj:** bağlantılarla tutulan, tekrar kullanılan ve yerinde düzenlenen bileşenler; dosyasını izleyen parça dosyaları, kapalı mekanizmalar, patlatılmış görünüşler, çakışma denetimi, tolerans zincirleri; motor, dişli, kayış, yük, yay ve sürtünmeyle hareket benzetimi: hızlar, bağlantı kuvvetleri, tork ve güç eğri olarak.",
        "**Makine elemanları:** gerçek evolvent dişli çiftleri (düz, helis, çavuş, iç, kremayer, konik, sonsuz vida), dayanımı hesaplanmış ve eş çalışır konumda; seçilen mile uyan ve yuvasını kendisi açan rulmanlar (ömür hesabıyla), kamalar, segmanlar, pimler ve keçeler; cıvata, somun ve pullar.",
        "**Teknik resim:** her birinde istenen sayıda görünüş bulunan çok sayfalı resimler; tam gizli çizgili izdüşüm, kesit ve detaylar, otomatik ve elle konan ölçüler, GD&T; modelin 3B toleransları resme ve STEP'e geçer; SVG, DXF ve PDF çıktısı.",
        "**Yeniden kullanım ve denetim:** tek tablodan parça aileleri, çalışırken izlenen kurallar (en ince duvar, boşluk, kütle), kendi özelliklerinizi her parçaya yerleştirme.",
        "**CAM:** kütükten parçaya birden çok bağlamalı işler (her işlem bir öncekinin bıraktığı malzemeden hesaplanır, çarpışmalar denetlenir); eğik takımla 4 ve 5 eksen frezeleme; çubuktan tornalama (kanal, diş ve kesme dahil); 2.5B kaba ve ince işleme, 3 eksen ince işleme, delme, 2B kesim ve V-oyma; ham parça simülasyonu; GRBL, LinuxCNC, Mach3, Fanuc ve Haas için G-kodu.",
        "**Analiz:** katıların, ince cidarların ve kaynaklı çerçevelerin dayanım etütleri: gerilme, doğal frekanslar, burkulma, ısı, akma ve yorulma ömrü (yapışık ya da birbirine basan parçalar dahil); ölçme, kesit, zebra ve eğim analizi; bir parçanın iki sürümünün yüz yüz farkı.",
        "**Dosyalar:** STEP (AP203/AP214/AP242, montaj, renk, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF ve DWG R14–R2018 (2B), STL, OBJ, 3MF okuma; STEP, IGES, STL, OBJ, 3MF, glTF ve 3D PDF yazma; kendi `.nbx` proje dosyası. Mesh'ler kesin yüzeyli katılara geri çevrilir.",
    ],
    build="Derleme ve çalıştırma",
    build_text="[`rust-toolchain.toml`](../../rust-toolchain.toml) içindeki Rust sürümü (rustup kendisi kurar) ve Vulkan, Metal ya da DirectX 12 destekli bir ekran kartı gerekir.",
    cmds=["program", "bir dosya aç", "pencere açmadan dönüştür", "biçim, birim, gövde, hacim, PMI", "yapay zekâ asistanları için MCP sunucusu"],
    releases="Windows, macOS ve Linux için hazır indirmeler [Releases](https://github.com/serhatBilal/Nurbix/releases) sayfasında.",
    python="0.1.0-beta.7'den başlayarak her [sürümde](https://github.com/serhatBilal/Nurbix/releases) modül Windows, macOS ve Linux için hazır gelir (Python 3.9+): sisteminizin `.whl` dosyasını indirip `pip install` ile kurun. `crates/py` Python modülü `nurbix`'i derler: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` bir Model Context Protocol sunucusudur: bir kez kaydedin (örneğin `claude mcp add nurbix -- nurbix mcp`), asistan katı oluşturup değiştirebilir, ölçebilir ve dışa aktarabilir.",
    ai_h="Yapay zekâ asistanları",
    contrib="Katkı",
    contrib_text="Hata bildirimleri, sorun çıkaran modeller, çeviriler ve kod memnuniyetle karşılanır — [CONTRIBUTING.md](../../CONTRIBUTING.md) dosyasına bakın. Yol haritası [docs/roadmap/tr.md](../roadmap/tr.md), değişiklikler [CHANGELOG.md](../../CHANGELOG.md) dosyasında.",
    licence="Lisans",
    licence_text="Nurbix özgür yazılımdır: GNU Genel Kamu Lisansı'nın 3. sürümü ya da (dilerseniz) daha sonraki bir sürümü koşullarıyla dağıtabilir ve değiştirebilirsiniz. HİÇBİR GARANTİ olmadan dağıtılır. Bağlayıcı olan, [LICENSE](../../LICENSE) dosyasındaki İngilizce metindir.",
    translated="Bu sayfa [İngilizce README'nin](../../README.md) çevirisidir; farklılık olursa İngilizcesi geçerlidir.",
)

T["zh"] = dict(
    tagline="一个小小的下载，精确的 CAD。",
    lead="基于自研 NURBS 内核、用 Rust 编写的参数化三维 CAD 程序：<br>"
         "草图、拉伸、圆角、装配、工程图、数控加工与分析 —— 支持 Windows、macOS 和 Linux，界面为英语和土耳其语。",
    hero_alt="在 Nurbix 中打开的 68 个零件的齿轮减速器",
    why="为什么选择 Nurbix",
    why_items=[
        "**精确实体。** 布尔运算、圆角、倒角和抽壳都保持精确的 B-Rep 面（平面、圆柱、圆锥、球、圆环和 NURBS），导出到 STEP 的是真实几何，而不是三角形。",
        "**一个程序包办一切。** 约束草图、可编辑历史的参数化特征、带配合的装配、工程图、生成 G 代码的 CAM，以及有限元分析。",
        "**能打开别人发来的文件。** 带 PMI 的 STEP、IGES、Parasolid XT、JT、Rhino `.3dm`、DXF/DWG、STL、OBJ 和 3MF。",
        "**小巧且注重隐私。** 只需下载几十 MB；无需账户，没有许可证服务器，没有遥测，可离线使用。",
        "**可编程。** 命令行、Python 模块，以及供 AI 助手使用的 MCP 服务器。",
    ],
    gallery="一览",
    more="更多",
    learn="几分钟上手",
    learn_text="程序自带的**课程**（Help ▸ Lessons）会一步步指出该点哪个按钮。[教程](../tutorials/en.md)（英文）带你从空白窗口做出完整的零件、工程图和 G 代码；其余内容见[用户指南](../guide/en.md)。",
    features="功能",
    feature_items=[
        "**草图：** 可在任意平面或平面面上绘制约束二维草图 —— 直线、矩形、圆、圆弧、多边形、槽、样条、椭圆、TrueType/OpenType 文字、修剪；23 种约束和可编辑尺寸。",
        "**实体：** 拉伸（可带拔模）、旋转、放样（锥度、扭转）、沿路径扫掠、管道、螺旋（弹簧、螺纹）、抽壳；在面上画草图即可开槽或加凸台。",
        "**曲线与曲面：** 空间样条、投影到实体上的曲线、交线；由曲线生成曲面、填充、G2 或 G3 连续的过渡、控制点造型、精确修剪、缝合与修复。",
        "**修改：** 精确的布尔并、差、交；圆角和倒角（可一次处理多条边，支持变半径、相切链和曲率连续 G2），角部过渡、孔、阵列、镜像；失败的特征会说明原因。",
        "**装配：** 由配合约束、可重复使用并可就地编辑的组件；跟随其文件更新的零件文件、闭环机构、爆炸视图、干涉检查、公差链；包含电机、齿轮、皮带、载荷、弹簧和摩擦的运动仿真，以曲线显示速度、关节力、扭矩和功率。",
        "**机械零件：** 具有真实渐开线齿形的齿轮副（直齿、斜齿、人字齿、内齿、齿条、锥齿、蜗轮蜗杆），校核强度并按啮合位置装入；与所选轴相配并自动切出安装槽的轴承（含寿命计算）、键、挡圈、销和油封；螺栓、螺母和垫圈。",
        "**工程图：** 多张图纸，每张可放任意数量的视图；带精确隐藏线的投影、剖视与局部视图，自动和手动标注的尺寸、GD&T；模型的 3D 公差会出现在图纸和 STEP 中；输出 SVG、DXF 和 PDF。",
        "**复用与检查：** 由一张表格生成的零件族、工作时持续监视的规则（最小壁厚、间隙、质量），以及可放到任何零件上的自定义特征。",
        "**CAM：** 从毛坯到零件的多次装夹加工任务（每道工序基于上一道留下的材料计算，并检查碰撞）；刀具倾斜的四轴和五轴铣削；棒料车削（切槽、螺纹、切断）；2.5 轴粗加工和精加工、3 轴精加工、钻孔、二维切割和 V 形雕刻；毛坯仿真；为 GRBL、LinuxCNC、Mach3、Fanuc 和 Haas 生成 G 代码。",
        "**分析：** 实体、薄壁和焊接框架的强度分析：应力、固有频率、屈曲、传热、屈服和疲劳寿命（包括粘合或接触的零件）；测量、剖切、斑马纹和拔模分析；逐面比较零件的两个版本。",
        "**文件：** 读取 STEP（AP203/AP214/AP242，装配、颜色、PMI）、IGES、Parasolid XT、JT 9/10、Rhino `.3dm`、DXF 和 DWG R14–R2018（二维）、STL、OBJ、3MF；写出 STEP、IGES、STL、OBJ、3MF、glTF 和 3D PDF；原生 `.nbx` 项目文件。网格可还原为具有精确曲面的实体。",
    ],
    build="构建与运行",
    build_text="需要 [`rust-toolchain.toml`](../../rust-toolchain.toml) 中指定的 Rust 工具链（rustup 会自动安装），以及支持 Vulkan、Metal 或 DirectX 12 的显卡。",
    cmds=["启动程序", "打开文件", "无窗口转换", "格式、单位、实体、体积、PMI", "供 AI 助手使用的 MCP 服务器"],
    releases="Windows、macOS 和 Linux 的安装包见 [Releases](https://github.com/serhatBilal/Nurbix/releases) 页面。",
    python="从 0.1.0-beta.7 起，每个[版本](https://github.com/serhatBilal/Nurbix/releases)都附带适用于 Windows、macOS 和 Linux 的现成模块（Python 3.9+）：下载对应系统的 `.whl` 文件并用 `pip install` 安装。`crates/py` 构建 Python 模块 `nurbix`：`cd crates/py && maturin develop --release`。",
    ai="`nurbix mcp` 是一个 Model Context Protocol 服务器：注册一次（例如 `claude mcp add nurbix -- nurbix mcp`），AI 助手就能创建、修改、测量和导出实体。",
    ai_h="AI 助手",
    contrib="参与贡献",
    contrib_text="欢迎提交错误报告、出问题的模型、翻译和代码 —— 请参阅 [CONTRIBUTING.md](../../CONTRIBUTING.md)。路线图见 [docs/roadmap/en.md](../roadmap/en.md)，更新记录见 [CHANGELOG.md](../../CHANGELOG.md)。",
    licence="许可证",
    licence_text="Nurbix 是自由软件：你可以依据 GNU 通用公共许可证第 3 版或（由你选择）任何更新版本的条款重新分发和修改它。本程序不提供任何担保。具有法律效力的是 [LICENSE](../../LICENSE) 中的英文原文。",
    translated="本页是[英文 README](../../README.md) 的翻译；如有出入，以英文版为准。",
)

T["ja"] = dict(
    tagline="小さなダウンロードで、正確な CAD を。",
    lead="独自の NURBS カーネルを持つ、Rust 製のパラメトリック 3D CAD：<br>"
         "スケッチ、押し出し、フィレット、アセンブリ、図面、CAM、解析 —— Windows・macOS・Linux 対応、英語とトルコ語の UI。",
    hero_alt="68 部品の歯車減速機を開いた Nurbix",
    why="Nurbix の特長",
    why_items=[
        "**正確なソリッド。** ブーリアン、フィレット、面取り、シェルの後も B-Rep 面（平面、円柱、円錐、球、トーラス、NURBS）が正確なまま残り、STEP に書き出すのは三角形ではなく本物の形状です。",
        "**ひとつのプログラムですべて。** 拘束スケッチ、編集できる履歴を持つパラメトリックフィーチャー、合致によるアセンブリ、図面、G コードを出力する CAM、有限要素解析。",
        "**受け取ったファイルを開けます。** PMI 付き STEP、IGES、Parasolid XT、JT、Rhino `.3dm`、DXF/DWG、STL、OBJ、3MF。",
        "**小さく、プライバシー重視。** 数十 MB のダウンロードひとつ。アカウント、ライセンスサーバー、テレメトリーは不要で、オフラインで動きます。",
        "**スクリプト対応。** コマンドライン、Python モジュール、AI アシスタント向けの MCP サーバー。",
    ],
    gallery="ひと目で",
    more="さらに",
    learn="数分で覚える",
    learn_text="プログラム内の**レッスン**（Help ▸ Lessons）が、押すボタンを一歩ずつ示します。[チュートリアル](../tutorials/en.md)（英語）で、空のウィンドウから部品、図面、G コードまで作れます。詳しくは[ユーザーガイド](../guide/en.md)をご覧ください。",
    features="機能",
    feature_items=[
        "**スケッチ：** 任意の平面や平らな面の上の拘束 2D スケッチ —— 線、長方形、円、円弧、多角形、長穴、スプライン、楕円、TrueType/OpenType の文字、トリム。23 種類の拘束と編集できる寸法。",
        "**ソリッド：** 押し出し（抜き勾配付き）、回転、ロフト（テーパー、ねじり）、パスに沿ったスイープ、パイプ、ヘリックス（ばね、ねじ）、シェル。面上のスケッチでポケットやボスを作成。",
        "**曲線と曲面：** 空間スプライン、ボディへの投影曲線、交線。曲線からの曲面、フィル、G2 または G3 連続のブレンド、制御点による造形、正確なトリム、縫合と修復。",
        "**編集：** 正確な和・差・積のブーリアン。フィレットと面取り（複数エッジの一括処理、可変半径、接線チェーン、曲率連続 G2 に対応）、コーナーブレンド、穴、パターン、ミラー。失敗したフィーチャーは理由を表示します。",
        "**アセンブリ：** 合致で組まれ、何度でも使えてその場で編集できるコンポーネント。元ファイルに追従する部品ファイル、閉ループ機構、分解図、干渉チェック、公差の連鎖。モーター、歯車、ベルト、荷重、ばね、摩擦を含む運動シミュレーションで、速度、ジョイントの力、トルク、動力を曲線で表示。",
        "**機械要素：** 正確なインボリュート歯形の歯車対（平、はすば、やまば、内歯、ラック、かさ、ウォーム）を強度計算し、かみ合う位置に配置。選んだ軸に合い、取付部も自動で加工する軸受（寿命計算付き）、キー、止め輪、ピン、オイルシール。ボルト、ナット、座金。",
        "**図面：** 複数シート、各シートに任意の数のビュー。正確な隠線付きの投影図・断面図・詳細図、自動および手動の寸法、GD&T。モデルの 3D 公差は図面と STEP に反映。SVG、DXF、PDF 出力。",
        "**再利用とチェック：** 1 つの表から作る部品ファミリ、作業中に監視されるルール（最小肉厚、すき間、質量）、どの部品にも配置できる自作フィーチャ。",
        "**CAM：** 素材から部品まで複数の段取りで加工するジョブ（各工程は前工程の残り材料から計算、干渉チェック付き）、工具を傾ける 4 軸・5 軸加工、棒材からの旋削（溝、ねじ、突切り）、2.5 軸の荒加工と仕上げ、3 軸仕上げ、穴あけ、2D 切断、V 彫り。素材シミュレーション。GRBL、LinuxCNC、Mach3、Fanuc、Haas 向け G コード。",
        "**解析：** ソリッド、薄肉、溶接フレームの強度解析：応力、固有振動数、座屈、熱、降伏、疲労寿命（接着や接触する部品も可）。計測、断面、ゼブラ、抜き勾配解析。部品の 2 つの版を面ごとに比較。",
        "**ファイル：** 読み込み —— STEP（AP203/AP214/AP242、アセンブリ、色、PMI）、IGES、Parasolid XT、JT 9/10、Rhino `.3dm`、DXF と DWG R14–R2018（2D）、STL、OBJ、3MF。書き出し —— STEP、IGES、STL、OBJ、3MF、glTF、3D PDF。ネイティブの `.nbx` プロジェクト。メッシュは正確な面を持つソリッドに戻せます。",
    ],
    build="ビルドと実行",
    build_text="[`rust-toolchain.toml`](../../rust-toolchain.toml) で指定された Rust ツールチェーン（rustup が自動でインストール）と、Vulkan・Metal・DirectX 12 対応の GPU が必要です。",
    cmds=["プログラムを起動", "ファイルを開く", "ウィンドウなしで変換", "形式、単位、ボディ、体積、PMI", "AI アシスタント向け MCP サーバー"],
    releases="Windows・macOS・Linux 用のビルド済みパッケージは [Releases](https://github.com/serhatBilal/Nurbix/releases) ページにあります。",
    python="0.1.0-beta.7 以降の各[リリース](https://github.com/serhatBilal/Nurbix/releases)には、Windows・macOS・Linux 用のビルド済みモジュール（Python 3.9+）が付属します。お使いのシステムの `.whl` ファイルをダウンロードして `pip install` してください。`crates/py` で Python モジュール `nurbix` をビルドします：`cd crates/py && maturin develop --release`。",
    ai="`nurbix mcp` は Model Context Protocol サーバーです。一度登録すれば（例：`claude mcp add nurbix -- nurbix mcp`）、アシスタントがソリッドを作成・変更・計測・書き出しできます。",
    ai_h="AI アシスタント",
    contrib="コントリビュート",
    contrib_text="バグ報告、問題の出るモデル、翻訳、コードを歓迎します —— [CONTRIBUTING.md](../../CONTRIBUTING.md) をご覧ください。ロードマップは [docs/roadmap/en.md](../roadmap/en.md)、変更履歴は [CHANGELOG.md](../../CHANGELOG.md) にあります。",
    licence="ライセンス",
    licence_text="Nurbix はフリーソフトウェアです。GNU 一般公衆利用許諾書バージョン 3、または（任意で）それ以降のバージョンの条件のもとで再配布・改変できます。一切の保証はありません。法的に有効なのは [LICENSE](../../LICENSE) の英語原文です。",
    translated="このページは[英語の README](../../README.md) の翻訳です。相違がある場合は英語版が優先されます。",
)

T["ko"] = dict(
    tagline="작은 다운로드 하나로 정확한 CAD를.",
    lead="자체 NURBS 커널 위에 Rust로 작성한 파라메트릭 3D CAD 프로그램:<br>"
         "스케치, 돌출, 필렛, 어셈블리, 도면, CAM, 해석 — Windows, macOS, Linux 지원, 영어와 터키어 UI.",
    hero_alt="68개 부품의 기어 감속기를 연 Nurbix",
    why="왜 Nurbix인가",
    why_items=[
        "**정확한 솔리드.** 불리언, 필렛, 모따기, 쉘 이후에도 B-Rep 면(평면, 원통, 원뿔, 구, 토러스, NURBS)이 정확하게 유지되어 STEP으로 내보내는 것은 삼각형이 아닌 실제 형상입니다.",
        "**하나의 프로그램으로 모두.** 구속 스케치, 편집 가능한 히스토리를 가진 파라메트릭 피처, 메이트 어셈블리, 도면, G 코드를 만드는 CAM, 유한요소 해석.",
        "**받은 파일을 엽니다.** PMI가 포함된 STEP, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ, 3MF.",
        "**작고 개인정보를 지킵니다.** 수십 MB 다운로드 하나. 계정, 라이선스 서버, 텔레메트리가 없고 오프라인에서 동작합니다.",
        "**스크립트 지원.** 명령줄, Python 모듈, AI 어시스턴트용 MCP 서버.",
    ],
    gallery="둘러보기",
    more="더 보기",
    learn="몇 분 만에 배우기",
    learn_text="프로그램 안의 **레슨**(Help ▸ Lessons)이 눌러야 할 버튼을 한 단계씩 알려 줍니다. [튜토리얼](../tutorials/en.md)(영어)은 빈 창에서 완성된 부품, 도면, G 코드까지 안내합니다. 나머지는 [사용자 가이드](../guide/en.md)를 참고하세요.",
    features="기능",
    feature_items=[
        "**스케치:** 임의의 평면이나 평평한 면 위의 구속 2D 스케치 — 선, 사각형, 원, 호, 다각형, 슬롯, 스플라인, 타원, TrueType/OpenType 문자, 자르기; 23가지 구속과 편집 가능한 치수.",
        "**솔리드:** 돌출(구배 포함), 회전, 로프트(테이퍼, 비틀기), 경로를 따른 스윕, 파이프, 나선(스프링, 나사), 쉘; 면 위 스케치로 포켓이나 보스를 만듭니다.",
        "**곡선과 곡면:** 공간 스플라인, 바디에 투영한 곡선, 교차 곡선; 곡선으로 만드는 곡면, 채우기, G2 또는 G3 연속 블렌드, 제어점 형상 편집, 정확한 트림, 봉합과 복구.",
        "**수정:** 정확한 합집합·차집합·교집합 불리언; 필렛과 모따기(여러 모서리 동시 처리, 가변 반경, 접선 체인, 곡률 연속 G2 포함), 모서리 블렌드, 구멍, 패턴, 미러; 실패한 피처는 이유를 보여 줍니다.",
        "**어셈블리:** 메이트로 구속되고, 반복 사용하며 제자리에서 편집하는 컴포넌트; 원본 파일을 따라가는 부품 파일, 닫힌 메커니즘, 분해도, 간섭 검사, 공차 누적; 모터, 기어, 벨트, 하중, 스프링, 마찰을 포함한 모션 시뮬레이션으로 속도, 조인트 힘, 토크, 동력을 곡선으로 표시.",
        "**기계요소:** 실제 인벌류트 치형의 기어 쌍(스퍼, 헬리컬, 헤링본, 내접, 랙, 베벨, 웜)을 강도까지 계산해 맞물린 상태로 배치; 선택한 축에 맞고 자리까지 스스로 가공하는 베어링(수명 계산 포함), 키, 멈춤링, 핀, 오일 실; 볼트, 너트, 와셔.",
        "**도면:** 시트마다 원하는 만큼의 뷰를 담는 여러 장의 도면; 정확한 은선이 있는 투영도·단면도·상세도, 자동 및 수동 치수, GD&T; 모델의 3D 공차가 도면과 STEP에 반영; SVG, DXF, PDF 출력.",
        "**재사용과 검사:** 하나의 표로 만드는 부품 패밀리, 작업 중 감시되는 규칙(최소 벽 두께, 간격, 질량), 어떤 부품에도 배치할 수 있는 사용자 피처.",
        "**CAM:** 소재에서 부품까지 여러 셋업으로 가공하는 작업(각 공정은 앞 공정이 남긴 소재에서 계산, 충돌 검사 포함); 공구를 기울이는 4축 및 5축 밀링; 봉재 선삭(홈, 나사, 절단); 2.5축 황삭과 정삭, 3축 정삭, 드릴링, 2D 절단, V 조각; 소재 시뮬레이션; GRBL, LinuxCNC, Mach3, Fanuc, Haas용 G 코드.",
        "**해석:** 솔리드, 얇은 벽, 용접 프레임의 강도 해석: 응력, 고유 진동수, 좌굴, 열, 항복, 피로 수명(접착되거나 접촉하는 부품 포함); 측정, 단면, 제브라, 구배 해석; 부품의 두 버전을 면별로 비교.",
        "**파일:** 읽기 — STEP(AP203/AP214/AP242, 어셈블리, 색상, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF 및 DWG R14–R2018(2D), STL, OBJ, 3MF; 쓰기 — STEP, IGES, STL, OBJ, 3MF, glTF, 3D PDF; 기본 `.nbx` 프로젝트. 메시는 정확한 면을 가진 솔리드로 되돌릴 수 있습니다.",
    ],
    build="빌드와 실행",
    build_text="[`rust-toolchain.toml`](../../rust-toolchain.toml)에 지정된 Rust 툴체인(rustup이 자동 설치)과 Vulkan, Metal 또는 DirectX 12를 지원하는 GPU가 필요합니다.",
    cmds=["프로그램 실행", "파일 열기", "창 없이 변환", "형식, 단위, 바디, 부피, PMI", "AI 어시스턴트용 MCP 서버"],
    releases="Windows, macOS, Linux용 설치 파일은 [Releases](https://github.com/serhatBilal/Nurbix/releases) 페이지에 있습니다.",
    python="0.1.0-beta.7부터 모든 [릴리스](https://github.com/serhatBilal/Nurbix/releases)에 Windows, macOS, Linux용으로 빌드된 모듈(Python 3.9+)이 포함됩니다. 시스템에 맞는 `.whl` 파일을 내려받아 `pip install`로 설치하세요. `crates/py`는 Python 모듈 `nurbix`를 빌드합니다: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp`는 Model Context Protocol 서버입니다. 한 번 등록하면(예: `claude mcp add nurbix -- nurbix mcp`) 어시스턴트가 솔리드를 만들고, 바꾸고, 측정하고, 내보낼 수 있습니다.",
    ai_h="AI 어시스턴트",
    contrib="기여하기",
    contrib_text="버그 보고, 문제가 생기는 모델, 번역, 코드 모두 환영합니다 — [CONTRIBUTING.md](../../CONTRIBUTING.md)를 참고하세요. 로드맵은 [docs/roadmap/en.md](../roadmap/en.md), 변경 내역은 [CHANGELOG.md](../../CHANGELOG.md)에 있습니다.",
    licence="라이선스",
    licence_text="Nurbix는 자유 소프트웨어입니다. GNU 일반 공중 사용 허가서 버전 3 또는 (선택에 따라) 그 이후 버전의 조건에 따라 재배포하고 수정할 수 있습니다. 어떠한 보증도 제공하지 않습니다. 법적 효력은 [LICENSE](../../LICENSE)의 영어 원문에 있습니다.",
    translated="이 페이지는 [영어 README](../../README.md)의 번역이며, 차이가 있으면 영어판이 우선합니다.",
)

T["de"] = dict(
    tagline="Exaktes CAD in einem kleinen Download.",
    lead="Ein parametrisches 3D-CAD-Programm auf eigenem NURBS-Kern, geschrieben in Rust:<br>"
         "skizzieren, extrudieren, verrunden, montieren, zeichnen, fertigen und berechnen — unter Windows, macOS und Linux, auf Englisch und Türkisch.",
    hero_alt="Nurbix mit einem Getriebe aus 68 Teilen",
    why="Warum Nurbix",
    why_items=[
        "**Exakte Volumenkörper.** Boolesche Operationen, Verrundungen, Fasen und Schalen behalten exakte B-Rep-Flächen (Ebenen, Zylinder, Kegel, Kugeln, Tori und NURBS) — was Sie als STEP exportieren, ist echte Geometrie, keine Dreiecke.",
        "**Alles in einem Programm.** Skizzen mit Bedingungen, parametrische Features mit bearbeitbarer Historie, Baugruppen mit Verknüpfungen, technische Zeichnungen, CAM mit G-Code und FEM.",
        "**Öffnet, was andere Ihnen schicken.** STEP mit PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ und 3MF.",
        "**Klein und privat.** Ein Download von wenigen zehn MB, kein Konto, kein Lizenzserver, keine Telemetrie. Funktioniert offline.",
        "**Skriptfähig.** Eine Kommandozeile, ein Python-Modul und ein MCP-Server, mit dem KI-Assistenten modellieren können.",
    ],
    gallery="Ein Rundgang",
    more="Mehr",
    learn="In wenigen Minuten gelernt",
    learn_text="Die **Lektionen** im Programm (Help ▸ Lessons) zeigen Schritt für Schritt, welcher Knopf zu drücken ist. Die [Tutorials](../tutorials/en.md) (Englisch) führen vom leeren Fenster zum fertigen Teil, zur Zeichnung und zum G-Code; das [Benutzerhandbuch](../guide/en.md) deckt den Rest ab.",
    features="Funktionen",
    feature_items=[
        "**Skizzen:** 2D-Skizzen mit Bedingungen auf jeder Ebene oder ebenen Fläche — Linien, Rechtecke, Kreise, Bögen, Polygone, Langlöcher, Splines, Ellipsen, Text aus TrueType/OpenType-Schriften, Trimmen; 23 Bedingungsarten und bearbeitbare Maße.",
        "**Körper:** Extrusion (mit Formschräge), Rotation, Loft (Verjüngung, Verdrehung), Sweep entlang eines Pfads, Rohr, Helix (Federn, Gewinde), Schale; Skizzen auf Flächen schneiden Taschen oder fügen Erhebungen hinzu.",
        "**Kurven und Flächen:** Splines im Raum, auf Körper projizierte Kurven, Schnittkurven; Flächen durch Kurven, Füllflächen, Übergänge mit G2- oder G3-Stetigkeit, Formen über Kontrollpunkte, exaktes Trimmen, Vernähen und Reparieren.",
        "**Bearbeiten:** exakte Vereinigung, Differenz und Schnitt; Verrundungen und Fasen (viele Kanten auf einmal, veränderlicher Radius, tangentiale Ketten, krümmungsstetig G2), Eckübergänge, Bohrungen, Muster, Spiegelungen; fehlgeschlagene Features sagen warum.",
        "**Baugruppen:** durch Verknüpfungen gehaltene Komponenten, mehrfach verwendbar und an Ort und Stelle bearbeitbar; Teiledateien, die ihrer Datei folgen, geschlossene Mechanismen, Explosionsansichten, Kollisionsprüfung, Toleranzketten; Bewegungssimulation mit Motoren, Zahnrädern, Riemen, Lasten, Federn und Reibung, mit Geschwindigkeiten, Gelenkkräften, Drehmoment und Leistung als Kurven.",
        "**Maschinenelemente:** Zahnradpaare mit echten Evolventenzähnen (gerade, schräg, Pfeil, innen, Zahnstange, Kegel, Schnecke), auf Festigkeit geprüft und im Eingriff eingesetzt; Lager mit Lebensdauer, Passfedern, Sicherungsringe, Stifte und Dichtringe, die zur gewählten Welle passen und ihren Sitz selbst schneiden; Schrauben, Muttern und Scheiben.",
        "**Zeichnungen:** mehrere Blätter mit beliebig vielen Ansichten; Projektionen, Schnitte und Details mit exakten verdeckten Kanten, automatische und von Hand gesetzte Maße, GD&T; die 3D-Toleranzen des Modells erscheinen in Zeichnung und STEP; Ausgabe als SVG, DXF und PDF.",
        "**Wiederverwenden und prüfen:** Teilefamilien aus einer Tabelle, Regeln, die während der Arbeit überwacht werden (dünnste Wand, Abstand, Masse), und eigene Features, die sich auf jedes Teil setzen lassen.",
        "**CAM:** Aufträge vom Rohteil bis zum fertigen Teil in mehreren Aufspannungen, jede Operation auf dem Material der vorigen, auf Kollisionen geprüft; 4- und 5-Achs-Fräsen mit geneigtem Werkzeug; Drehen von der Stange mit Nuten, Gewinden und Abstechen; 2,5D-Schruppen und -Schlichten, 3-Achs-Schlichten, Bohren, 2D-Schneiden und V-Gravur; Rohteilsimulation; G-Code für GRBL, LinuxCNC, Mach3, Fanuc und Haas.",
        "**Analyse:** Festigkeitsstudien für Volumen, dünne Wände und Schweißrahmen: Spannung, Eigenfrequenzen, Knicken, Wärme, Fließen und Ermüdung, auch für verklebte oder sich berührende Teile; Messen, Schnitte, Zebrastreifen und Formschrägenanalyse; zwei Fassungen eines Teils Fläche für Fläche verglichen.",
        "**Dateien:** liest STEP (AP203/AP214/AP242, Baugruppen, Farben, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF und DWG R14–R2018 (2D), STL, OBJ, 3MF; schreibt STEP, IGES, STL, OBJ, 3MF, glTF und 3D-PDF; eigene `.nbx`-Projekte. Netze werden in Volumenkörper mit exakten Flächen zurückverwandelt.",
    ],
    build="Bauen und starten",
    build_text="Nötig sind die in [`rust-toolchain.toml`](../../rust-toolchain.toml) festgelegte Rust-Toolchain (rustup installiert sie selbst) und eine GPU mit Vulkan, Metal oder DirectX 12.",
    cmds=["das Programm", "eine Datei öffnen", "ohne Fenster konvertieren", "Format, Einheiten, Körper, Volumen, PMI", "MCP-Server für KI-Assistenten"],
    releases="Fertige Downloads für Windows, macOS und Linux gibt es auf der Seite [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="Ab 0.1.0-beta.7 liegt das Modul jeder [Version](https://github.com/serhatBilal/Nurbix/releases) fertig für Windows, macOS und Linux bei (Python 3.9+): die `.whl`-Datei Ihres Systems herunterladen und mit `pip install` installieren. `crates/py` baut das Python-Modul `nurbix`: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` ist ein Model-Context-Protocol-Server: einmal registrieren (zum Beispiel `claude mcp add nurbix -- nurbix mcp`), und ein Assistent kann Körper erstellen, ändern, messen und exportieren.",
    ai_h="KI-Assistenten",
    contrib="Mitmachen",
    contrib_text="Fehlerberichte, Modelle, die etwas kaputt machen, Übersetzungen und Code sind willkommen — siehe [CONTRIBUTING.md](../../CONTRIBUTING.md). Die Roadmap steht in [docs/roadmap/en.md](../roadmap/en.md), die Änderungen in [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Lizenz",
    licence_text="Nurbix ist freie Software: Sie können sie unter den Bedingungen der GNU General Public License, Version 3 oder (nach Ihrer Wahl) jeder späteren Version, weitergeben und verändern. Sie wird OHNE JEDE GEWÄHRLEISTUNG verbreitet. Rechtlich verbindlich ist der englische Text in [LICENSE](../../LICENSE).",
    translated="Diese Seite ist eine Übersetzung der [englischen README](../../README.md); bei Abweichungen gilt die englische Fassung.",
)

T["fr"] = dict(
    tagline="De la CAO exacte en un petit téléchargement.",
    lead="Un logiciel de CAO 3D paramétrique sur son propre noyau NURBS, écrit en Rust :<br>"
         "esquisser, extruder, congéer, assembler, dessiner, usiner et calculer — sous Windows, macOS et Linux, en anglais et en turc.",
    hero_alt="Nurbix avec un réducteur de 68 pièces",
    why="Pourquoi Nurbix",
    why_items=[
        "**Des solides exacts.** Les opérations booléennes, congés, chanfreins et coques gardent des faces B-Rep exactes (plans, cylindres, cônes, sphères, tores et NURBS) : ce que vous exportez en STEP est la vraie géométrie, pas des triangles.",
        "**Tout dans un seul logiciel.** Esquisses contraintes, fonctions paramétriques avec un historique modifiable, assemblages avec contraintes, mises en plan, FAO avec G-code et calcul par éléments finis.",
        "**Ouvre ce qu'on vous envoie.** STEP avec PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ et 3MF.",
        "**Léger et respectueux de la vie privée.** Un téléchargement de quelques dizaines de Mo, sans compte, sans serveur de licences, sans télémétrie. Fonctionne hors ligne.",
        "**Scriptable.** Une ligne de commande, un module Python et un serveur MCP pour que les assistants IA puissent modéliser.",
    ],
    gallery="Un aperçu",
    more="Encore plus",
    learn="Prise en main en quelques minutes",
    learn_text="Les **leçons** du logiciel (Help ▸ Lessons) montrent pas à pas sur quel bouton appuyer. Les [tutoriels](../tutorials/en.md) (en anglais) vous mènent d'une fenêtre vide à une pièce finie, une mise en plan et du G-code ; le [guide de l'utilisateur](../guide/en.md) couvre le reste.",
    features="Fonctionnalités",
    feature_items=[
        "**Esquisses :** esquisses 2D contraintes sur tout plan ou face plane — lignes, rectangles, cercles, arcs, polygones, oblongs, splines, ellipses, texte en polices TrueType/OpenType, ajustement ; 23 types de contraintes et des cotes modifiables.",
        "**Solides :** extrusion (avec dépouille), révolution, lissage (conicité, torsion), balayage le long d'un chemin, tube, hélice (ressorts, filetages), coque ; une esquisse sur une face creuse une poche ou ajoute un bossage.",
        "**Courbes et surfaces :** splines dans l'espace, courbes projetées sur un corps, intersections ; surfaces par des courbes, remplissages, raccords en continuité G2 ou G3, mise en forme par points de contrôle, ajustement exact, couture et réparation.",
        "**Modification :** union, soustraction et intersection exactes ; congés et chanfreins (plusieurs arêtes à la fois, rayon variable, chaînes tangentes, continuité de courbure G2), raccords de coins, perçages, répétitions, symétries ; une fonction en échec dit pourquoi.",
        "**Assemblages :** composants tenus par des contraintes, réutilisables et modifiables sur place ; fichiers de pièces qui suivent leur source, mécanismes fermés, vues éclatées, contrôle des interférences, chaînes de cotes ; simulation de mouvement avec moteurs, engrenages, courroies, charges, ressorts et frottement : vitesses, efforts dans les liaisons, couple et puissance sous forme de courbes.",
        "**Éléments de machines :** couples d'engrenages à vraies dents en développante (droits, hélicoïdaux, à chevrons, intérieurs, crémaillère, coniques, vis sans fin), vérifiés en résistance et placés en prise ; roulements avec leur durée de vie, clavettes, anneaux d'arrêt, goupilles et joints adaptés à l'arbre choisi, qui taillent eux-mêmes leur logement ; vis, écrous et rondelles.",
        "**Dessins :** plusieurs feuilles avec autant de vues que voulu ; projections, coupes et détails aux lignes cachées exactes, cotes automatiques ou placées à la main, GD&T ; les tolérances 3D du modèle passent dans le dessin et le STEP ; sortie SVG, DXF et PDF.",
        "**Réutiliser et vérifier :** familles de pièces à partir d'un seul tableau, règles surveillées pendant le travail (paroi la plus mince, jeu, masse), et fonctions personnelles à placer sur n'importe quelle pièce.",
        "**FAO :** travaux du brut à la pièce en plusieurs posages, chaque opération partant de la matière laissée par la précédente, avec contrôle des collisions ; fraisage 4 et 5 axes avec l'outil incliné ; tournage en barre avec gorges, filetages et tronçonnage ; ébauche et finition 2,5D, finition 3 axes, perçage, découpe 2D et gravure en V ; simulation du brut ; G-code pour GRBL, LinuxCNC, Mach3, Fanuc et Haas.",
        "**Analyse :** études de résistance des solides, parois minces et châssis soudés : contraintes, fréquences propres, flambement, thermique, plasticité et fatigue, y compris de pièces collées ou en contact ; mesures, coupes, zébrures et analyse de dépouille ; deux versions d'une pièce comparées face par face.",
        "**Fichiers :** lecture de STEP (AP203/AP214/AP242, assemblages, couleurs, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF et DWG R14–R2018 (2D), STL, OBJ, 3MF ; écriture de STEP, IGES, STL, OBJ, 3MF, glTF et PDF 3D ; projets natifs `.nbx`. Les maillages sont reconvertis en solides à faces exactes.",
    ],
    build="Compiler et lancer",
    build_text="Il faut la chaîne d'outils Rust fixée dans [`rust-toolchain.toml`](../../rust-toolchain.toml) (rustup l'installe tout seul) et un GPU compatible Vulkan, Metal ou DirectX 12.",
    cmds=["le logiciel", "ouvrir un fichier", "convertir sans fenêtre", "format, unités, corps, volume, PMI", "serveur MCP pour assistants IA"],
    releases="Des versions prêtes à installer pour Windows, macOS et Linux sont sur la page [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="À partir de 0.1.0-beta.7, chaque [version](https://github.com/serhatBilal/Nurbix/releases) fournit le module prêt à l'emploi pour Windows, macOS et Linux (Python 3.9+) : téléchargez le fichier `.whl` de votre système et installez-le avec `pip install`. `crates/py` compile le module Python `nurbix` : `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` est un serveur Model Context Protocol : enregistrez-le une fois (par exemple `claude mcp add nurbix -- nurbix mcp`) et un assistant peut créer, modifier, mesurer et exporter des solides.",
    ai_h="Assistants IA",
    contrib="Contribuer",
    contrib_text="Les rapports de bogues, les modèles qui posent problème, les traductions et le code sont les bienvenus — voir [CONTRIBUTING.md](../../CONTRIBUTING.md). La feuille de route est dans [docs/roadmap/en.md](../roadmap/en.md) et les changements dans [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Licence",
    licence_text="Nurbix est un logiciel libre : vous pouvez le redistribuer et le modifier selon les termes de la Licence publique générale GNU, version 3 ou (à votre choix) toute version ultérieure. Il est distribué SANS AUCUNE GARANTIE. Seul le texte anglais de [LICENSE](../../LICENSE) fait foi.",
    translated="Cette page est une traduction du [README anglais](../../README.md) ; en cas de divergence, la version anglaise prévaut.",
)

T["es"] = dict(
    tagline="CAD exacto en una descarga pequeña.",
    lead="Un programa de CAD 3D paramétrico sobre su propio núcleo NURBS, escrito en Rust:<br>"
         "croquizar, extruir, redondear, ensamblar, dibujar, mecanizar y analizar — en Windows, macOS y Linux, en inglés y turco.",
    hero_alt="Nurbix con un reductor de 68 piezas",
    why="Por qué Nurbix",
    why_items=[
        "**Sólidos exactos.** Las operaciones booleanas, redondeos, chaflanes y vaciados mantienen caras B-Rep exactas (planos, cilindros, conos, esferas, toros y NURBS): lo que exportas a STEP es la geometría real, no triángulos.",
        "**Todo en un solo programa.** Croquis con restricciones, operaciones paramétricas con historial editable, ensamblajes con relaciones, planos técnicos, CAM con código G y análisis por elementos finitos.",
        "**Abre lo que te envían.** STEP con PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ y 3MF.",
        "**Pequeño y privado.** Una descarga de unas decenas de MB, sin cuenta, sin servidor de licencias y sin telemetría. Funciona sin conexión.",
        "**Programable.** Línea de comandos, un módulo de Python y un servidor MCP para que los asistentes de IA modelen con él.",
    ],
    gallery="Un recorrido",
    more="Más",
    learn="Apréndelo en pocos minutos",
    learn_text="Las **lecciones** del propio programa (Help ▸ Lessons) muestran paso a paso qué botón pulsar. Los [tutoriales](../tutorials/en.md) (en inglés) te llevan de una ventana vacía a una pieza terminada, un plano y código G; la [guía del usuario](../guide/en.md) cubre el resto.",
    features="Funciones",
    feature_items=[
        "**Croquis:** croquis 2D con restricciones en cualquier plano o cara plana — líneas, rectángulos, círculos, arcos, polígonos, ranuras, splines, elipses, texto con fuentes TrueType/OpenType, recorte; 23 tipos de restricciones y cotas editables.",
        "**Sólidos:** extrusión (con ángulo de desmoldeo), revolución, recubrimiento (conicidad, torsión), barrido a lo largo de una trayectoria, tubo, hélice (resortes, roscas), vaciado; un croquis sobre una cara corta cajeras o añade salientes.",
        "**Curvas y superficies:** splines en el espacio, curvas proyectadas sobre cuerpos, intersecciones; superficies por curvas, rellenos, transiciones con continuidad G2 o G3, modelado por puntos de control, recorte exacto, cosido y reparación.",
        "**Modificar:** unión, resta e intersección exactas; redondeos y chaflanes (varias aristas a la vez, radio variable, cadenas tangentes, continuidad de curvatura G2), uniones de esquinas, taladros, patrones, simetrías; las operaciones fallidas explican por qué.",
        "**Ensamblajes:** componentes sujetos por relaciones, reutilizables y editables en su sitio; archivos de pieza que siguen a su original, mecanismos cerrados, vistas explosionadas, control de interferencias, cadenas de tolerancias; simulación de movimiento con motores, engranajes, correas, cargas, muelles y fricción, con velocidades, fuerzas en las articulaciones, par y potencia en curvas.",
        "**Elementos de máquinas:** pares de engranajes con dientes de evolvente reales (rectos, helicoidales, en espiga, interiores, cremallera, cónicos, sinfín), comprobados a resistencia y colocados engranados; rodamientos con su vida útil, chavetas, anillos de retención, pasadores y retenes que se ajustan al eje elegido y tallan su propio asiento; tornillos, tuercas y arandelas.",
        "**Planos:** varias hojas con tantas vistas como se quiera; proyecciones, cortes y detalles con líneas ocultas exactas, cotas automáticas y puestas a mano, GD&T; las tolerancias 3D del modelo pasan al plano y al STEP; salida en SVG, DXF y PDF.",
        "**Reutilizar y comprobar:** familias de piezas desde una sola tabla, reglas vigiladas mientras se trabaja (pared más fina, holgura, masa) y operaciones propias que se colocan en cualquier pieza.",
        "**CAM:** trabajos del bloque a la pieza en varias sujeciones, cada operación sobre el material que dejó la anterior, con control de colisiones; fresado en 4 y 5 ejes con la herramienta inclinada; torneado desde barra con ranuras, roscas y tronzado; desbaste y acabado 2,5D, acabado en 3 ejes, taladrado, corte 2D y grabado en V; simulación del material; código G para GRBL, LinuxCNC, Mach3, Fanuc y Haas.",
        "**Análisis:** estudios de resistencia de sólidos, paredes delgadas y estructuras soldadas: tensiones, frecuencias naturales, pandeo, calor, fluencia y fatiga, también de piezas pegadas o en contacto; mediciones, secciones, cebra y análisis de desmoldeo; dos versiones de una pieza comparadas cara a cara.",
        "**Archivos:** lee STEP (AP203/AP214/AP242, ensamblajes, colores, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF y DWG R14–R2018 (2D), STL, OBJ, 3MF; escribe STEP, IGES, STL, OBJ, 3MF, glTF y PDF 3D; proyectos nativos `.nbx`. Las mallas se convierten de nuevo en sólidos con caras exactas.",
    ],
    build="Compilar y ejecutar",
    build_text="Se necesita la versión de Rust fijada en [`rust-toolchain.toml`](../../rust-toolchain.toml) (rustup la instala sola) y una GPU con Vulkan, Metal o DirectX 12.",
    cmds=["el programa", "abrir un archivo", "convertir sin ventana", "formato, unidades, cuerpos, volumen, PMI", "servidor MCP para asistentes de IA"],
    releases="Las descargas listas para Windows, macOS y Linux están en la página de [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="Desde la 0.1.0-beta.7, cada [versión](https://github.com/serhatBilal/Nurbix/releases) incluye el módulo ya compilado para Windows, macOS y Linux (Python 3.9+): descarga el archivo `.whl` de tu sistema e instálalo con `pip install`. `crates/py` compila el módulo de Python `nurbix`: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` es un servidor Model Context Protocol: regístralo una vez (por ejemplo `claude mcp add nurbix -- nurbix mcp`) y un asistente podrá crear, cambiar, medir y exportar sólidos.",
    ai_h="Asistentes de IA",
    contrib="Contribuir",
    contrib_text="Los informes de errores, los modelos que rompen algo, las traducciones y el código son bienvenidos — consulta [CONTRIBUTING.md](../../CONTRIBUTING.md). La hoja de ruta está en [docs/roadmap/en.md](../roadmap/en.md) y los cambios en [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Licencia",
    licence_text="Nurbix es software libre: puedes redistribuirlo y modificarlo bajo los términos de la Licencia Pública General de GNU, versión 3 o (a tu elección) cualquier versión posterior. Se distribuye SIN NINGUNA GARANTÍA. El texto legalmente válido es el inglés de [LICENSE](../../LICENSE).",
    translated="Esta página es una traducción del [README en inglés](../../README.md); si hay diferencias, prevalece la versión inglesa.",
)

T["pt"] = dict(
    tagline="CAD exato num download pequeno.",
    lead="Um programa de CAD 3D paramétrico sobre seu próprio núcleo NURBS, escrito em Rust:<br>"
         "esboçar, extrudar, arredondar, montar, desenhar, usinar e analisar — no Windows, macOS e Linux, em inglês e turco.",
    hero_alt="Nurbix com um redutor de 68 peças",
    why="Por que Nurbix",
    why_items=[
        "**Sólidos exatos.** Operações booleanas, arredondamentos, chanfros e cascas mantêm faces B-Rep exatas (planos, cilindros, cones, esferas, toros e NURBS): o que você exporta para STEP é a geometria real, não triângulos.",
        "**Tudo num só programa.** Esboços com restrições, recursos paramétricos com histórico editável, montagens com restrições, desenhos técnicos, CAM com código G e análise por elementos finitos.",
        "**Abre o que te enviam.** STEP com PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ e 3MF.",
        "**Pequeno e privado.** Um download de algumas dezenas de MB, sem conta, sem servidor de licenças, sem telemetria. Funciona offline.",
        "**Programável.** Linha de comando, um módulo Python e um servidor MCP para que assistentes de IA modelem com ele.",
    ],
    gallery="Um passeio",
    more="Mais",
    learn="Aprenda em poucos minutos",
    learn_text="As **lições** do próprio programa (Help ▸ Lessons) mostram passo a passo qual botão apertar. Os [tutoriais](../tutorials/en.md) (em inglês) levam de uma janela vazia a uma peça pronta, um desenho e código G; o [guia do usuário](../guide/en.md) cobre o resto.",
    features="Recursos",
    feature_items=[
        "**Esboços:** esboços 2D com restrições em qualquer plano ou face plana — linhas, retângulos, círculos, arcos, polígonos, rasgos, splines, elipses, texto com fontes TrueType/OpenType, aparar; 23 tipos de restrição e cotas editáveis.",
        "**Sólidos:** extrusão (com ângulo de saída), revolução, loft (afunilamento, torção), varredura ao longo de um caminho, tubo, hélice (molas, roscas), casca; esboços em faces abrem cavidades ou adicionam ressaltos.",
        "**Curvas e superfícies:** splines no espaço, curvas projetadas em corpos, interseções; superfícies por curvas, preenchimentos, transições com continuidade G2 ou G3, modelagem por pontos de controle, corte exato, costura e reparo.",
        "**Modificar:** união, subtração e interseção exatas; arredondamentos e chanfros (várias arestas de uma vez, raio variável, cadeias tangentes, continuidade de curvatura G2), concordâncias de cantos, furos, padrões, espelhamentos; recursos que falham dizem por quê.",
        "**Montagens:** componentes presos por restrições, reutilizáveis e editáveis no lugar; arquivos de peça que acompanham o original, mecanismos fechados, vistas explodidas, verificação de interferência, cadeias de tolerâncias; simulação de movimento com motores, engrenagens, correias, cargas, molas e atrito, com velocidades, forças nas juntas, torque e potência em curvas.",
        "**Elementos de máquinas:** pares de engrenagens com dentes de evolvente reais (retos, helicoidais, espinha de peixe, internos, cremalheira, cônicos, sem-fim), verificados quanto à resistência e colocados engrenados; rolamentos com sua vida útil, chavetas, anéis de retenção, pinos e retentores que se ajustam ao eixo escolhido e cortam o próprio alojamento; parafusos, porcas e arruelas.",
        "**Desenhos:** várias folhas com quantas vistas quiser; projeções, cortes e detalhes com linhas ocultas exatas, cotas automáticas e colocadas à mão, GD&T; as tolerâncias 3D do modelo vão para o desenho e o STEP; saída em SVG, DXF e PDF.",
        "**Reutilizar e verificar:** famílias de peças a partir de uma única tabela, regras vigiadas durante o trabalho (parede mais fina, folga, massa) e recursos próprios que podem ser colocados em qualquer peça.",
        "**CAM:** trabalhos do bloco à peça em várias fixações, cada operação sobre o material deixado pela anterior, com verificação de colisões; fresamento em 4 e 5 eixos com a ferramenta inclinada; torneamento a partir de barra com canais, roscas e corte; desbaste e acabamento 2,5D, acabamento em 3 eixos, furação, corte 2D e gravação em V; simulação do bloco; código G para GRBL, LinuxCNC, Mach3, Fanuc e Haas.",
        "**Análise:** estudos de resistência de sólidos, paredes finas e estruturas soldadas: tensões, frequências naturais, flambagem, calor, escoamento e fadiga, também de peças coladas ou em contato; medição, cortes, zebra e análise de ângulo de saída; duas versões de uma peça comparadas face a face.",
        "**Arquivos:** lê STEP (AP203/AP214/AP242, montagens, cores, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF e DWG R14–R2018 (2D), STL, OBJ, 3MF; grava STEP, IGES, STL, OBJ, 3MF, glTF e PDF 3D; projetos nativos `.nbx`. As malhas são convertidas de volta em sólidos com faces exatas.",
    ],
    build="Compilar e executar",
    build_text="É preciso a versão do Rust fixada em [`rust-toolchain.toml`](../../rust-toolchain.toml) (o rustup a instala sozinho) e uma GPU com Vulkan, Metal ou DirectX 12.",
    cmds=["o programa", "abrir um arquivo", "converter sem janela", "formato, unidades, corpos, volume, PMI", "servidor MCP para assistentes de IA"],
    releases="Downloads prontos para Windows, macOS e Linux estão na página de [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="A partir da 0.1.0-beta.7, cada [versão](https://github.com/serhatBilal/Nurbix/releases) traz o módulo pronto para Windows, macOS e Linux (Python 3.9+): baixe o arquivo `.whl` do seu sistema e instale com `pip install`. `crates/py` compila o módulo Python `nurbix`: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` é um servidor Model Context Protocol: registre-o uma vez (por exemplo `claude mcp add nurbix -- nurbix mcp`) e um assistente poderá criar, alterar, medir e exportar sólidos.",
    ai_h="Assistentes de IA",
    contrib="Contribuir",
    contrib_text="Relatos de erros, modelos que quebram algo, traduções e código são bem-vindos — veja [CONTRIBUTING.md](../../CONTRIBUTING.md). O roteiro está em [docs/roadmap/en.md](../roadmap/en.md) e as mudanças em [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Licença",
    licence_text="Nurbix é software livre: você pode redistribuí-lo e modificá-lo sob os termos da Licença Pública Geral GNU, versão 3 ou (a seu critério) qualquer versão posterior. É distribuído SEM NENHUMA GARANTIA. O texto juridicamente válido é o inglês de [LICENSE](../../LICENSE).",
    translated="Esta página é uma tradução do [README em inglês](../../README.md); em caso de divergência, vale a versão em inglês.",
)

T["ru"] = dict(
    tagline="Точный CAD в одной небольшой загрузке.",
    lead="Параметрическая 3D CAD-программа на собственном NURBS-ядре, написанная на Rust:<br>"
         "эскизы, выдавливание, скругления, сборки, чертежи, ЧПУ и расчёты — для Windows, macOS и Linux, на английском и турецком.",
    hero_alt="Nurbix с редуктором из 68 деталей",
    why="Почему Nurbix",
    why_items=[
        "**Точные тела.** Булевы операции, скругления, фаски и оболочки сохраняют точные B-Rep-грани (плоскости, цилиндры, конусы, сферы, торы и NURBS): в STEP уходит настоящая геометрия, а не треугольники.",
        "**Всё в одной программе.** Эскизы с ограничениями, параметрические операции с редактируемой историей, сборки с сопряжениями, чертежи, CAM с G-кодом и МКЭ-анализ.",
        "**Открывает то, что вам присылают.** STEP с PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ и 3MF.",
        "**Маленькая и приватная.** Одна загрузка в несколько десятков МБ, без учётной записи, сервера лицензий и телеметрии. Работает офлайн.",
        "**Скриптуемая.** Командная строка, модуль Python и MCP-сервер, через который моделировать могут ИИ-ассистенты.",
    ],
    gallery="Обзор",
    more="Ещё",
    learn="Освоить за несколько минут",
    learn_text="**Уроки** в самой программе (Help ▸ Lessons) шаг за шагом показывают, какую кнопку нажать. [Уроки](../tutorials/en.md) (на английском) проведут от пустого окна до готовой детали, чертежа и G-кода; остальное — в [руководстве пользователя](../guide/en.md).",
    features="Возможности",
    feature_items=[
        "**Эскизы:** 2D-эскизы с ограничениями на любой плоскости или плоской грани — отрезки, прямоугольники, окружности, дуги, многоугольники, пазы, сплайны, эллипсы, текст шрифтами TrueType/OpenType, обрезка; 23 типа ограничений и редактируемые размеры.",
        "**Тела:** выдавливание (с уклоном), вращение, лофт (сужение, закрутка), протягивание по траектории, труба, спираль (пружины, резьба), оболочка; эскиз на грани вырезает карман или добавляет бобышку.",
        "**Кривые и поверхности:** сплайны в пространстве, кривые, спроецированные на тело, линии пересечения; поверхности по кривым, заполнение, сопряжения с непрерывностью G2 или G3, формообразование контрольными точками, точная обрезка, сшивка и исправление.",
        "**Редактирование:** точные объединение, вычитание и пересечение; скругления и фаски (сразу несколько рёбер, переменный радиус, касательные цепочки, непрерывность кривизны G2), сопряжения углов, отверстия, массивы, зеркала; неудачная операция объясняет причину.",
        "**Сборки:** компоненты на сопряжениях, используемые многократно и редактируемые на месте; файлы деталей, следующие за своим источником, замкнутые механизмы, разнесённые виды, проверка пересечений, размерные цепи; моделирование движения с двигателями, зубчатыми и ремёнными передачами, нагрузками, пружинами и трением: скорости, силы в шарнирах, момент и мощность в виде кривых.",
        "**Детали машин:** зубчатые пары с настоящим эвольвентным зубом (прямозубые, косозубые, шевронные, внутренние, рейка, конические, червячные), проверенные на прочность и поставленные в зацепление; подшипники с расчётом ресурса, шпонки, стопорные кольца, штифты и манжеты, которые подбираются под выбранный вал и сами вырезают себе место; болты, гайки и шайбы.",
        "**Чертежи:** несколько листов с любым числом видов; проекции, разрезы и выносные виды с точными невидимыми линиями, автоматические и проставленные вручную размеры, GD&T; 3D-допуски модели переходят в чертёж и STEP; вывод в SVG, DXF и PDF.",
        "**Повторное использование и проверка:** семейства деталей из одной таблицы, правила, отслеживаемые во время работы (минимальная толщина стенки, зазор, масса), и собственные элементы, которые можно поставить на любую деталь.",
        "**CAM:** обработка от заготовки до детали за несколько установов, каждая операция по материалу после предыдущей, с проверкой столкновений; 4- и 5-осевое фрезерование с наклоном инструмента; токарная обработка из прутка с канавками, резьбой и отрезкой; черновая и чистовая 2,5D-обработка, 3-осевая чистовая, сверление, 2D-резка и V-гравировка; симуляция заготовки; G-код для GRBL, LinuxCNC, Mach3, Fanuc и Haas.",
        "**Анализ:** расчёты прочности твёрдых тел, тонких стенок и сварных рам: напряжения, собственные частоты, устойчивость, тепло, текучесть и усталость, в том числе для склеенных и соприкасающихся деталей; измерения, сечения, зебра и анализ уклонов; две версии детали сравниваются грань за гранью.",
        "**Файлы:** чтение STEP (AP203/AP214/AP242, сборки, цвета, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF и DWG R14–R2018 (2D), STL, OBJ, 3MF; запись STEP, IGES, STL, OBJ, 3MF, glTF и 3D PDF; собственные проекты `.nbx`. Сетки превращаются обратно в тела с точными гранями.",
    ],
    build="Сборка и запуск",
    build_text="Нужны версия Rust, указанная в [`rust-toolchain.toml`](../../rust-toolchain.toml) (rustup установит её сам), и видеокарта с Vulkan, Metal или DirectX 12.",
    cmds=["программа", "открыть файл", "конвертировать без окна", "формат, единицы, тела, объём, PMI", "MCP-сервер для ИИ-ассистентов"],
    releases="Готовые сборки для Windows, macOS и Linux — на странице [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="Начиная с 0.1.0-beta.7 к каждому [выпуску](https://github.com/serhatBilal/Nurbix/releases) прилагается готовый модуль для Windows, macOS и Linux (Python 3.9+): скачайте файл `.whl` для своей системы и установите его через `pip install`. `crates/py` собирает модуль Python `nurbix`: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` — сервер Model Context Protocol: зарегистрируйте его один раз (например, `claude mcp add nurbix -- nurbix mcp`), и ассистент сможет создавать, изменять, измерять и экспортировать тела.",
    ai_h="ИИ-ассистенты",
    contrib="Участие",
    contrib_text="Сообщения об ошибках, модели, на которых что-то ломается, переводы и код приветствуются — см. [CONTRIBUTING.md](../../CONTRIBUTING.md). План развития — в [docs/roadmap/en.md](../roadmap/en.md), изменения — в [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Лицензия",
    licence_text="Nurbix — свободная программа: её можно распространять и изменять на условиях GNU General Public License версии 3 или (по вашему выбору) любой более поздней версии. Она распространяется БЕЗ КАКИХ-ЛИБО ГАРАНТИЙ. Юридическую силу имеет английский текст в [LICENSE](../../LICENSE).",
    translated="Эта страница — перевод [английского README](../../README.md); при расхождениях действует английская версия.",
)

T["it"] = dict(
    tagline="CAD esatto in un piccolo download.",
    lead="Un programma CAD 3D parametrico sul proprio kernel NURBS, scritto in Rust:<br>"
         "schizzare, estrudere, raccordare, assemblare, disegnare, lavorare e analizzare — su Windows, macOS e Linux, in inglese e turco.",
    hero_alt="Nurbix con un riduttore di 68 pezzi",
    why="Perché Nurbix",
    why_items=[
        "**Solidi esatti.** Operazioni booleane, raccordi, smussi e svuotamenti mantengono facce B-Rep esatte (piani, cilindri, coni, sfere, tori e NURBS): ciò che esporti in STEP è la geometria vera, non triangoli.",
        "**Tutto in un solo programma.** Schizzi vincolati, funzioni parametriche con cronologia modificabile, assiemi con vincoli, disegni tecnici, CAM con G-code e analisi agli elementi finiti.",
        "**Apre ciò che ti mandano.** STEP con PMI, IGES, Parasolid XT, JT, Rhino `.3dm`, DXF/DWG, STL, OBJ e 3MF.",
        "**Piccolo e riservato.** Un download di poche decine di MB, senza account, server di licenze o telemetria. Funziona offline.",
        "**Programmabile.** Riga di comando, un modulo Python e un server MCP con cui gli assistenti IA possono modellare.",
    ],
    gallery="Uno sguardo",
    more="Altro",
    learn="Si impara in pochi minuti",
    learn_text="Le **lezioni** nel programma (Help ▸ Lessons) mostrano passo passo quale pulsante premere. I [tutorial](../tutorials/en.md) (in inglese) portano da una finestra vuota a un pezzo finito, a un disegno e al G-code; la [guida utente](../guide/en.md) copre il resto.",
    features="Funzionalità",
    feature_items=[
        "**Schizzi:** schizzi 2D vincolati su qualsiasi piano o faccia piana — linee, rettangoli, cerchi, archi, poligoni, asole, spline, ellissi, testo con font TrueType/OpenType, taglio; 23 tipi di vincolo e quote modificabili.",
        "**Solidi:** estrusione (con sformo), rivoluzione, loft (rastremazione, torsione), sweep lungo un percorso, tubo, elica (molle, filetti), svuotamento; uno schizzo su una faccia scava tasche o aggiunge sporgenze.",
        "**Curve e superfici:** spline nello spazio, curve proiettate sui corpi, intersezioni; superfici da curve, riempimenti, raccordi con continuità G2 o G3, modellazione per punti di controllo, taglio esatto, cucitura e riparazione.",
        "**Modifica:** unione, sottrazione e intersezione esatte; raccordi e smussi (più spigoli insieme, raggio variabile, catene tangenti, continuità di curvatura G2), raccordi d'angolo, fori, serie, specchiature; le funzioni fallite dicono perché.",
        "**Assiemi:** componenti tenuti da vincoli, riutilizzabili e modificabili sul posto; file di parte che seguono l'originale, meccanismi chiusi, viste esplose, controllo delle interferenze, catene di tolleranze; simulazione del movimento con motori, ingranaggi, cinghie, carichi, molle e attrito, con velocità, forze nei giunti, coppia e potenza in forma di curve.",
        "**Elementi di macchine:** coppie di ingranaggi con veri denti a evolvente (dritti, elicoidali, a freccia, interni, cremagliera, conici, a vite), verificate a resistenza e montate in presa; cuscinetti con la loro durata, linguette, anelli elastici, spine e tenute che si adattano all'albero scelto e ricavano da soli la propria sede; viti, dadi e rondelle.",
        "**Disegni:** più fogli con tutte le viste che si vogliono; proiezioni, sezioni e dettagli con linee nascoste esatte, quote automatiche e messe a mano, GD&T; le tolleranze 3D del modello passano nel disegno e nello STEP; uscita in SVG, DXF e PDF.",
        "**Riutilizzare e verificare:** famiglie di parti da un'unica tabella, regole controllate mentre si lavora (parete più sottile, gioco, massa) e funzioni proprie da mettere su qualsiasi pezzo.",
        "**CAM:** lavori dal grezzo al pezzo in più piazzamenti, ogni operazione sul materiale lasciato dalla precedente, con controllo delle collisioni; fresatura a 4 e 5 assi con l'utensile inclinato; tornitura da barra con gole, filetti e troncatura; sgrossatura e finitura 2,5D, finitura a 3 assi, foratura, taglio 2D e incisione a V; simulazione del grezzo; G-code per GRBL, LinuxCNC, Mach3, Fanuc e Haas.",
        "**Analisi:** studi di resistenza di solidi, pareti sottili e telai saldati: tensioni, frequenze proprie, instabilità, calore, snervamento e fatica, anche di parti incollate o a contatto; misure, sezioni, zebra e analisi dello sformo; due versioni di un pezzo confrontate faccia per faccia.",
        "**File:** legge STEP (AP203/AP214/AP242, assiemi, colori, PMI), IGES, Parasolid XT, JT 9/10, Rhino `.3dm`, DXF e DWG R14–R2018 (2D), STL, OBJ, 3MF; scrive STEP, IGES, STL, OBJ, 3MF, glTF e PDF 3D; progetti nativi `.nbx`. Le mesh vengono riconvertite in solidi con facce esatte.",
    ],
    build="Compilare ed eseguire",
    build_text="Servono la versione di Rust fissata in [`rust-toolchain.toml`](../../rust-toolchain.toml) (rustup la installa da sé) e una GPU con Vulkan, Metal o DirectX 12.",
    cmds=["il programma", "aprire un file", "convertire senza finestra", "formato, unità, corpi, volume, PMI", "server MCP per assistenti IA"],
    releases="I download pronti per Windows, macOS e Linux sono nella pagina [Releases](https://github.com/serhatBilal/Nurbix/releases).",
    python="Dalla 0.1.0-beta.7 ogni [versione](https://github.com/serhatBilal/Nurbix/releases) include il modulo già pronto per Windows, macOS e Linux (Python 3.9+): scarica il file `.whl` del tuo sistema e installalo con `pip install`. `crates/py` compila il modulo Python `nurbix`: `cd crates/py && maturin develop --release`.",
    ai="`nurbix mcp` è un server Model Context Protocol: registralo una volta (per esempio `claude mcp add nurbix -- nurbix mcp`) e un assistente potrà creare, modificare, misurare ed esportare solidi.",
    ai_h="Assistenti IA",
    contrib="Contribuire",
    contrib_text="Segnalazioni di bug, modelli che rompono qualcosa, traduzioni e codice sono benvenuti — vedi [CONTRIBUTING.md](../../CONTRIBUTING.md). La roadmap è in [docs/roadmap/en.md](../roadmap/en.md) e le modifiche in [CHANGELOG.md](../../CHANGELOG.md).",
    licence="Licenza",
    licence_text="Nurbix è software libero: puoi ridistribuirlo e modificarlo secondo i termini della GNU General Public License, versione 3 o (a tua scelta) qualsiasi versione successiva. È distribuito SENZA ALCUNA GARANZIA. Fa fede il testo inglese di [LICENSE](../../LICENSE).",
    translated="Questa pagina è una traduzione del [README inglese](../../README.md); in caso di differenze prevale la versione inglese.",
)

# The English gallery heading words (README.md itself is written by hand).
EN = dict(gallery="A look around", more="More")
# The extra pictures (docs/images/<name>.webp, made by scripts/readme_images.py):
# (name, demo scene, theme, captions in LANGS order). Three per row, under "More".
MORE = [
    ('reducer-motion', 'reducer-motion', 'dark', [
        'A gear reducer in motion, with the forces in its joints',
        'Çalışan bir dişli redüktör ve bağlantılarındaki kuvvetler',
        '运转中的齿轮减速器及其关节受力',
        '動く歯車減速機とジョイントに働く力',
        '움직이는 기어 감속기와 조인트에 걸리는 힘',
        'Ein Getriebe in Bewegung, mit den Kräften in den Gelenken',
        'Un réducteur en mouvement, avec les efforts dans ses liaisons',
        'Un reductor en movimiento, con las fuerzas en sus articulaciones',
        'Um redutor em movimento, com as forças nas juntas',
        'Редуктор в движении и силы в его шарнирах',
        'Un riduttore in moto, con le forze nei suoi giunti',
    ]),
    ('turning', 'lathe-play', 'dark', [
        'A shaft turned from bar',
        'Çubuktan tornalanan bir mil',
        '棒料车削的轴',
        '棒材から旋削する軸',
        '봉재에서 선삭하는 축',
        'Eine Welle, von der Stange gedreht',
        'Un arbre tourné dans la barre',
        'Un eje torneado desde barra',
        'Um eixo torneado a partir de barra',
        'Вал, точёный из прутка',
        'Un albero tornito da barra',
    ]),
    ('five-axis', 'job-lean-play', 'dark', [
        'Five axis milling with a leaning tool',
        'Eğik takımla 5 eksen frezeleme',
        '刀具倾斜的五轴铣削',
        '工具を傾ける 5 軸加工',
        '공구를 기울이는 5축 밀링',
        '5-Achs-Fräsen mit geneigtem Werkzeug',
        "Fraisage 5 axes avec l'outil incliné",
        'Fresado en 5 ejes con la herramienta inclinada',
        'Fresamento em 5 eixos com a ferramenta inclinada',
        '5-осевое фрезерование с наклоном инструмента',
        "Fresatura a 5 assi con l'utensile inclinato",
    ]),
    ('gears', 'gears', 'dark', [
        'A pair of helical gears with true teeth',
        'Evolvent dişleriyle bir helis dişli çifti',
        '具有真实齿形的斜齿轮副',
        '正確な歯形のはすば歯車対',
        '실제 치형의 헬리컬 기어 쌍',
        'Ein Schrägzahnradpaar mit echten Zähnen',
        "Un couple d'engrenages hélicoïdaux à vraies dents",
        'Un par de engranajes helicoidales con dientes reales',
        'Um par de engrenagens helicoidais com dentes reais',
        'Косозубая пара с настоящими зубьями',
        'Una coppia di ingranaggi elicoidali con denti veri',
    ]),
    ('elements', 'element', 'dark', [
        'Bearings, keys and seals that fit the shaft',
        'Mile uyan rulman, kama ve keçeler',
        '与轴相配的轴承、键和油封',
        '軸に合う軸受、キー、オイルシール',
        '축에 맞는 베어링, 키, 오일 실',
        'Lager, Passfedern und Dichtringe, passend zur Welle',
        "Roulements, clavettes et joints adaptés à l'arbre",
        'Rodamientos, chavetas y retenes a la medida del eje',
        'Rolamentos, chavetas e retentores que servem no eixo',
        'Подшипники, шпонки и манжеты под вал',
        "Cuscinetti, linguette e tenute su misura dell'albero",
    ]),
    ('lessons', 'lesson-1', 'dark', [
        'A lesson inside the program',
        'Programın içindeki bir ders',
        '程序内的课程',
        'プログラム内のレッスン',
        '프로그램 안의 레슨',
        'Eine Lektion im Programm',
        'Une leçon dans le logiciel',
        'Una lección dentro del programa',
        'Uma lição dentro do programa',
        'Урок внутри программы',
        'Una lezione nel programma',
    ]),
    ('text', 'text', 'dark', [
        'Text from any font, made solid',
        'Herhangi bir yazı tipinden katı yazı',
        '任意字体的立体文字',
        '任意フォントの文字を立体に',
        '어떤 글꼴이든 입체 문자로',
        'Text aus jeder Schrift als Körper',
        'Du texte en relief, avec toute police',
        'Texto sólido con cualquier fuente',
        'Texto sólido com qualquer fonte',
        'Объёмный текст любым шрифтом',
        'Testo solido con qualsiasi font',
    ]),
    ('helix', 'helix', 'dark', [
        'A spring along a helix',
        'Helis boyunca bir yay',
        '沿螺旋线的弹簧',
        'ヘリックスに沿ったばね',
        '나선을 따른 스프링',
        'Eine Feder entlang einer Helix',
        "Un ressort le long d'une hélice",
        'Un resorte a lo largo de una hélice',
        'Uma mola ao longo de uma hélice',
        'Пружина по спирали',
        "Una molla lungo un'elica",
    ]),
    ('thread', 'thread', 'dark', [
        'A cut M10 thread',
        'Açılmış bir M10 diş',
        '切削的 M10 螺纹',
        'M10 のねじ切り',
        'M10 나사 가공',
        'Ein geschnittenes M10-Gewinde',
        'Un filetage M10 taillé',
        'Una rosca M10 tallada',
        'Uma rosca M10 cortada',
        'Нарезанная резьба M10',
        'Una filettatura M10',
    ]),
    ('sheet-metal', 'sheet-metal', 'dark', [
        'Sheet metal and its flat pattern',
        'Sac levha ve açınımı',
        '钣金件及其展开图',
        '板金とその展開図',
        '판금과 전개도',
        'Blechteil und seine Abwicklung',
        'Une tôle et son développé',
        'Chapa y su desarrollo',
        'Chapa e sua planificação',
        'Листовая деталь и её развёртка',
        'Lamiera e il suo sviluppo',
    ]),
    ('mold', 'mold', 'dark', [
        'A mould split into core and cavity',
        'Maça ve boşluğa ayrılmış bir kalıp',
        '分为型芯和型腔的模具',
        'コアとキャビティに分けた金型',
        '코어와 캐비티로 나눈 금형',
        'Eine Form, geteilt in Kern und Kavität',
        'Un moule séparé en noyau et empreinte',
        'Un molde dividido en macho y cavidad',
        'Um molde dividido em macho e cavidade',
        'Форма, разделённая на пуансон и матрицу',
        'Uno stampo diviso in maschio e cavità',
    ]),
    ('motion', 'motion', 'dark', [
        'A motion study with collision check',
        'Çarpışma denetimli hareket çalışması',
        '带碰撞检查的运动分析',
        '衝突チェック付きのモーションスタディ',
        '충돌 검사가 있는 모션 스터디',
        'Bewegungsstudie mit Kollisionsprüfung',
        'Une étude de mouvement avec collisions',
        'Un estudio de movimiento con colisiones',
        'Um estudo de movimento com colisões',
        'Анализ движения с проверкой столкновений',
        'Uno studio del moto con collisioni',
    ]),
    ('interference', 'interference', 'dark', [
        'Interference check of an assembly',
        'Bir montajın çakışma denetimi',
        '装配体干涉检查',
        'アセンブリの干渉チェック',
        '어셈블리 간섭 검사',
        'Kollisionsprüfung einer Baugruppe',
        "Détection d'interférences",
        'Detección de interferencias',
        'Verificação de interferências',
        'Проверка пересечений в сборке',
        'Controllo interferenze di un assieme',
    ]),
    ('drawing-aligned', 'drawing-aligned', 'dark', [
        'A drawing with tolerances and an aligned section',
        'Toleranslı ve hizalı kesitli bir teknik resim',
        '带公差和旋转剖视的工程图',
        '公差と回転断面付きの図面',
        '공차와 정렬 단면이 있는 도면',
        'Zeichnung mit Toleranzen und ausgerichtetem Schnitt',
        'Mise en plan avec tolérances et coupe alignée',
        'Plano con tolerancias y corte alineado',
        'Desenho com tolerâncias e corte alinhado',
        'Чертёж с допусками и ломаным разрезом',
        'Disegno con tolleranze e sezione allineata',
    ]),
    ('drawing-more', 'drawing-more', 'dark', [
        'Stepped section, auxiliary and broken views',
        'Kademeli kesit, yardımcı ve kırık görünüş',
        '阶梯剖、辅助视图和断裂视图',
        '階段断面、補助投影図、破断図',
        '계단 단면, 보조 투상도, 파단도',
        'Stufenschnitt, Hilfs- und Bruchansicht',
        'Coupe brisée, vue auxiliaire et vue interrompue',
        'Corte escalonado, vista auxiliar y vista partida',
        'Corte em degraus, vista auxiliar e vista interrompida',
        'Ступенчатый разрез, дополнительный вид и вид с разрывом',
        'Sezione a gradini, vista ausiliaria e interrotta',
    ]),
    ('finish', 'finish', 'dark', [
        '3-axis finishing toolpaths',
        '3 eksen ince işleme takım yolları',
        '三轴精加工刀路',
        '3 軸仕上げツールパス',
        '3축 정삭 공구 경로',
        '3-Achs-Schlichtbahnen',
        'Parcours de finition 3 axes',
        'Trayectorias de acabado en 3 ejes',
        'Percursos de acabamento em 3 eixos',
        'Траектории 3-осевой чистовой обработки',
        'Percorsi di finitura a 3 assi',
    ]),
    ('drill', 'drill', 'dark', [
        'Drilling cycles found from the holes',
        'Deliklerden bulunan delme çevrimleri',
        '根据孔自动识别的钻孔循环',
        '穴から見つけた穴あけサイクル',
        '구멍에서 찾은 드릴링 사이클',
        'Bohrzyklen, aus den Bohrungen erkannt',
        'Cycles de perçage trouvés depuis les trous',
        'Ciclos de taladrado hallados en los agujeros',
        'Ciclos de furação a partir dos furos',
        'Циклы сверления, найденные по отверстиям',
        'Cicli di foratura trovati dai fori',
    ]),
    ('vcarve', 'vcarve', 'dark', [
        'V-carving text',
        'Yazıya V-oyma',
        'V 形雕刻文字',
        '文字の V 彫り',
        '문자 V 조각',
        'V-Gravur eines Textes',
        "Gravure en V d'un texte",
        'Grabado en V de un texto',
        'Gravação em V de um texto',
        'V-гравировка текста',
        'Incisione a V di un testo',
    ]),
    ('modal', 'modal', 'dark', [
        'Natural frequencies and mode shapes',
        'Doğal frekanslar ve mod şekilleri',
        '固有频率和振型',
        '固有振動数とモード形状',
        '고유 진동수와 모드 형상',
        'Eigenfrequenzen und Eigenformen',
        'Fréquences propres et modes',
        'Frecuencias naturales y modos',
        'Frequências naturais e modos',
        'Собственные частоты и формы',
        'Frequenze proprie e modi di vibrare',
    ]),
    ('thermal', 'thermal', 'dark', [
        'Steady heat transfer',
        'Kararlı ısı transferi',
        '稳态传热',
        '定常伝熱解析',
        '정상 상태 열전달',
        'Stationäre Wärmeleitung',
        'Transfert thermique stationnaire',
        'Transferencia de calor estacionaria',
        'Transferência de calor estacionária',
        'Стационарная теплопередача',
        'Trasmissione del calore stazionaria',
    ]),
    ('bonded', 'bonded', 'dark', [
        'Stress in a bonded assembly',
        'Yapışık bir montajda gerilme',
        '粘合装配体的应力',
        '接着アセンブリの応力',
        '접착 어셈블리의 응력',
        'Spannung in einer verklebten Baugruppe',
        'Contraintes dans un assemblage collé',
        'Tensiones en un ensamblaje pegado',
        'Tensões numa montagem colada',
        'Напряжения в склеенной сборке',
        'Tensioni in un assieme incollato',
    ]),
    ('curvature', 'curvature', 'dark', [
        'Curvature analysis',
        'Eğrilik analizi',
        '曲率分析',
        '曲率解析',
        '곡률 해석',
        'Krümmungsanalyse',
        'Analyse de courbure',
        'Análisis de curvatura',
        'Análise de curvatura',
        'Анализ кривизны',
        'Analisi della curvatura',
    ]),
    ('zebra', 'zebra', 'dark', [
        'Zebra stripes for surface quality',
        'Yüzey kalitesi için zebra çizgileri',
        '检查曲面质量的斑马纹',
        '面品質を見るゼブラ表示',
        '표면 품질을 보는 제브라 줄무늬',
        'Zebrastreifen für die Flächengüte',
        'Zébrures pour la qualité des surfaces',
        'Cebra para la calidad de superficie',
        'Zebra para a qualidade das superfícies',
        'Зебра для оценки качества поверхностей',
        'Zebratura per la qualità delle superfici',
    ]),
    ('draft', 'draft', 'dark', [
        'Draft analysis for moulding',
        'Kalıplama için eğim analizi',
        '用于模具的拔模分析',
        '成形のための抜き勾配解析',
        '성형을 위한 구배 해석',
        'Formschrägenanalyse',
        'Analyse de dépouille pour le moulage',
        'Análisis de desmoldeo',
        'Análise de ângulo de saída',
        'Анализ уклонов для литья',
        'Analisi dello sformo',
    ]),
    ('deviation', 'deviation', 'dark', [
        'A 3D scan compared with the model',
        '3B taramanın modelle karşılaştırılması',
        '三维扫描与模型的比较',
        '3D スキャンとモデルの比較',
        '3D 스캔과 모델 비교',
        'Ein 3D-Scan im Vergleich zum Modell',
        'Un scan 3D comparé au modèle',
        'Un escaneo 3D comparado con el modelo',
        'Um escaneamento 3D comparado ao modelo',
        'Сравнение 3D-скана с моделью',
        'Una scansione 3D confrontata con il modello',
    ]),
    ('surfaces', 'surfaces', 'light', [
        'Freeform surfaces: skin, Coons and Gordon',
        'Serbest yüzeyler: kaplama, Coons ve Gordon',
        '自由曲面：蒙皮、Coons 与 Gordon',
        '自由曲面：スキン、Coons、Gordon',
        '자유 곡면: 스킨, Coons, Gordon',
        'Freiformflächen: Skin, Coons und Gordon',
        'Surfaces libres : habillage, Coons et Gordon',
        'Superficies libres: recubrimiento, Coons y Gordon',
        'Superfícies livres: skin, Coons e Gordon',
        'Поверхности свободной формы: скиннинг, Кунс и Гордон',
        'Superfici libere: skin, Coons e Gordon',
    ]),
    ('sketch-pattern', 'sketch-pattern', 'dark', [
        'A sketch with patterns and symmetry',
        'Çoğaltma ve simetrili bir eskiz',
        '带阵列和对称的草图',
        'パターンと対称のスケッチ',
        '패턴과 대칭이 있는 스케치',
        'Skizze mit Mustern und Symmetrie',
        'Une esquisse avec répétitions et symétrie',
        'Un croquis con patrones y simetría',
        'Um esboço com padrões e simetria',
        'Эскиз с массивами и симметрией',
        'Uno schizzo con serie e simmetria',
    ]),
    ('weldment', 'weldment', 'dark', [
        'A weldment frame from a sketch',
        'Bir eskizden kaynaklı çerçeve',
        '由草图生成的焊件框架',
        'スケッチから作る溶接フレーム',
        '스케치로 만든 용접 프레임',
        'Ein Schweißrahmen aus einer Skizze',
        'Un cadre mécano-soudé depuis une esquisse',
        'Un bastidor soldado a partir de un croquis',
        'Uma estrutura soldada a partir de um esboço',
        'Сварная рама по эскизу',
        'Un telaio saldato da uno schizzo',
    ]),
    ('mixedcorner', 'mixedcorner', 'dark', [
        'A blended corner where rounds meet',
        'Yuvarlatmaların buluştuğu köşe geçişi',
        '圆角交汇处的角部过渡',
        'フィレットが交わるコーナーのブレンド',
        '필렛이 만나는 모서리 블렌드',
        'Eckübergang, wo Verrundungen zusammentreffen',
        'Un raccord de coin où les congés se rejoignent',
        'Una esquina donde se unen los redondeos',
        'Um canto onde os arredondamentos se encontram',
        'Сопряжение угла, где сходятся скругления',
        "Un raccordo d'angolo dove si incontrano i raccordi",
    ]),
    ('relief', 'relief', 'dark', [
        'A relief (lithophane) from a picture',
        'Bir resimden kabartma (litofan)',
        '由图片生成的浮雕（光影浮雕）',
        '画像から作るレリーフ（リトフェイン）',
        '이미지로 만든 부조(리소페인)',
        'Ein Relief (Lithophanie) aus einem Bild',
        'Un relief (lithophanie) depuis une image',
        'Un relieve (litofanía) a partir de una imagen',
        'Um relevo (litofania) a partir de uma imagem',
        'Рельеф (литофания) по картинке',
        "Un rilievo (litofania) da un'immagine",
    ]),
]
MORE_GALLERY = [(f"docs/images/{name}.webp", dict(zip([c for c, _, _ in LANGS], caps)))
                for name, _, _, caps in MORE]


def lang_bar(here):
    """The language links, from README.md (here=None) or from docs/readme."""
    out = []
    for code, suffix, name in LANGS:
        if suffix == here:
            out.append(f"<b>{name}</b>")
            continue
        if here is None:
            href = f"docs/readme/README.{suffix}.md" if suffix else "README.md"
        else:
            href = f"README.{suffix}.md" if suffix else "../../README.md"
        out.append(f'<a href="{href}">{name}</a>')
    return '<p align="center">' + " · ".join(out) + "</p>"


def grid(items, lang, prefix, cols):
    rows = ["| " + " | ".join([""] * cols) + " |", "|" + ":---:|" * cols]
    for k in range(0, len(items), cols):
        cells = []
        for src, caps in items[k:k + cols]:
            cap = caps[lang]
            if lang == "tr":  # the site has its pictures with the Turkish interface too
                src = src.replace("/img/en/", "/img/tr/")
            cells.append(f'<img src="{prefix}{src}" alt="{cap}"><br>**{cap}**')
        cells += [""] * (cols - len(cells))
        rows.append("| " + " | ".join(cells) + " |")
    return "\n".join(rows)


def gallery(lang, prefix):
    words = EN if lang == "en" else T[lang]
    parts = [grid(GALLERY, lang, prefix, 2)]
    if MORE_GALLERY:
        parts.append(f"<details open>\n<summary><b>{words['more']}</b></summary>\n\n"
                     + grid(MORE_GALLERY, lang, prefix, 3) + "\n\n</details>")
    return "\n\n".join(parts)


def translated(lang, suffix):
    t = T[lang]
    p = "../../"
    cmd_lines = [
        ("cargo run --release -p nurbix", t["cmds"][0]),
        ("cargo run --release -p nurbix -- model.step", t["cmds"][1]),
        ("cargo run --release -p nurbix -- convert a.step a.stl", t["cmds"][2]),
        ("cargo run --release -p nurbix -- info model.step", t["cmds"][3]),
        ("cargo run --release -p nurbix -- mcp", t["cmds"][4]),
    ]
    w = max(len(c) for c, _ in cmd_lines) + 2
    cmds = "\n".join(f"{c.ljust(w)}# {d}" for c, d in cmd_lines)
    bullets = lambda xs: "\n".join(f"- {x}" for x in xs)
    return f"""<!-- Generated by scripts/readme_i18n.py from its tables: change it there. -->
{lang_bar(suffix)}

<p align="center">
  <img src="{p}assets/icons/nurbix-128.png" width="96" height="96" alt="Nurbix">
</p>

<h1 align="center">Nurbix</h1>

<p align="center">
  <b>{t['tagline']}</b><br>
  {t['lead']}
</p>

<p align="center">
  <a href="https://github.com/serhatBilal/Nurbix/releases"><img src="https://img.shields.io/github/v/release/serhatBilal/Nurbix?include_prereleases&label=download" alt="Download"></a>
  <a href="{p}LICENSE"><img src="https://img.shields.io/badge/licence-GPL--3.0--or--later-blue" alt="GPL-3.0-or-later"></a>
  <img src="https://img.shields.io/badge/written%20in-Rust-orange" alt="Rust">
  <img src="https://img.shields.io/badge/platforms-Windows%20%7C%20macOS%20%7C%20Linux-lightgrey" alt="Windows, macOS, Linux">
  <img src="https://img.shields.io/badge/status-beta-yellow" alt="beta">
</p>

<p align="center">
  <img src="{p}site/src/assets/img/{'tr' if lang == 'tr' else 'en'}/hero.webp" width="860" alt="{t['hero_alt']}">
</p>

> {t['translated']}

## {t['why']}
{bullets(t['why_items'])}

## {t['gallery']}

{gallery(lang, p)}

## {t['learn']}
{t['learn_text']}

{grid(TUTORIALS, lang, p, 3)}

## {t['features']}
{bullets(t['feature_items'])}

## {t['build']}
{t['build_text']}

```sh
git clone https://github.com/serhatBilal/Nurbix.git
cd Nurbix
{cmds}
```

{t['releases']}

### Python
{t['python']}

```python
import nurbix
plate = nurbix.box(80, 40, 8) - nurbix.cylinder(4.5, 20).moved(30, 20, -5)
edges = [e.index for e in plate.edges if e.kind == "line" and abs(e.length - 8) < 1e-6]
plate = plate.fillet(3, edges)
print(plate.volume, plate.closed)
nurbix.write("plate.step", [plate])
```

### {t['ai_h']}
{t['ai']}

## {t['contrib']}
{t['contrib_text']}

## {t['licence']}
Copyright © 2025–2026 Serhat Bilal.

{t['licence_text']}
"""


def readme_en(text):
    """README.md with its language bar and gallery brought up to date."""
    def between(text, start, end, body):
        a, b = text.index(start), text.index(end)
        return text[:a + len(start)] + "\n" + body + "\n" + text[b:]
    text = between(text, "<!-- languages -->", "<!-- /languages -->", lang_bar(None))
    return between(text, "<!-- gallery -->", "<!-- /gallery -->", gallery("en", ""))


def main():
    check = "--check" in sys.argv
    want = {}
    for code, suffix, _ in LANGS:
        if suffix:
            want[os.path.join(OUT, f"README.{suffix}.md")] = translated(code, suffix)
    readme = os.path.join(ROOT, "README.md")
    want[readme] = readme_en(open(readme, encoding="utf-8").read())
    stale = []
    for path, text in want.items():
        old = open(path, encoding="utf-8").read() if os.path.exists(path) else None
        if old != text:
            stale.append(os.path.relpath(path, ROOT))
            if not check:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)
    if check and stale:
        print("not up to date (run python3 scripts/readme_i18n.py):", *stale)
        sys.exit(1)
    print(("stale: " if check else "written: ") + (", ".join(stale) or "none"))


if __name__ == "__main__":
    main()
