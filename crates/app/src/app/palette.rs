//! Command search (Ctrl+K): the menu commands by name (English, or Turkish words), run from
//! the keyboard: type, pick with ↑ ↓, run with Enter, leave with Esc.

use super::leave::Go;
use super::NurbixApp;
use crate::files::Cad;
use crate::i18n::tr;
use crate::keys::Keys;
use crate::model::{world_bounds, Analysis, Geometry};
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use crate::sketcher::{Join, SketchSession};
use eframe::egui::{self, Key, Modifiers};
use nurbix_mesh::csg::BoolOp;

/// A command of the menus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Cmd {
    OpenProject,
    Save,
    SaveAs,
    Revisions,
    Team,
    Record,
    Macros,
    PlayAgain,
    ManyFiles,
    Comment,
    Templates,
    Plugins,
    Render,
    Film,
    Looks,
    SeeThrough,
    Mold,
    New,
    Import,
    ExportStep,
    ExportIges,
    ExportSat,
    ExportStl,
    ExportObj,
    Export3mf,
    ExportGlb,
    ExportPdf3d,
    ExportPage,
    ExportDrawing,
    PrintDrawing,
    CheckDrawing,
    Undo,
    Redo,
    Again,
    Duplicate,
    Move,
    Delete,
    Parameters,
    Family,
    OwnFeature,
    MakeFeature,
    AddBox,
    AddCylinder,
    AddSphere,
    AddCone,
    AddTorus,
    Freeform,
    SketchXy,
    SketchXz,
    SketchYz,
    Reference,
    Pattern,
    Shell,
    Fillet,
    Chamfer,
    RoundCorner,
    FullRound,
    SketchCut,
    SketchBoss,
    SketchSplit,
    Hole,
    FeaturePattern,
    StandardPart,
    Gears,
    MachineElement,
    Chain,
    Changes,
    Knit,
    Loft,
    Sweep,
    Component,
    InsertPart,
    EditInPlace,
    Mirror,
    MirrorX,
    MirrorY,
    MirrorZ,
    Boolean,
    Split,
    SplitFaces,
    Unify,
    MeshToSolid,
    ScanFaces,
    Scans,
    Lattice,
    Roughing,
    Finishing25,
    Finishing,
    Drilling,
    SimulateStock,
    Thread,
    Fea,
    FitAll,
    Isometric,
    Front,
    Right,
    Top,
    Orthographic,
    ShadedFaces,
    Edges,
    Grid,
    Pmi,
    PmiList,
    Tolerances,
    Bom,
    Interference,
    CutParts,
    Moving,
    Rules,
    Zebra,
    AnalysisOff,
    Gaussian,
    Mean,
    Draft,
    Section,
    SelectFaces,
    Measure,
    SelectEdges,
    EdgesLike,
    Halo,
    About,
    RepairMesh,
    SmoothMesh,
    Deviation,
    Relief,
    Minkowski,
    Cut2d,
    VCarve,
    OpenGcode,
    ToolLibrary,
    CuttingData,
    Nesting,
    Controllers,
    MachiningJob,
    Turning,
    WireCutting,
    SaveJob,
    Settings,
    ToggleTheme,
    ToggleTree,
    Mate,
    ReleaseMate,
    Explode,
    SheetMetal,
    SheetFromSketch,
    FlatPattern,
    ToSheet,
    LoftedSheet,
    Gussets,
    EndPlates,
    WeldBeads,
    CuttingPlan,
    Skeleton,
    Pipes,
    Hose,
    Harness,
    Frame,
    EdgeWall,
    BendLine,
    SheetTabs,
    PunchForm,
    MoveFace,
    DraftFaces,
    DeleteFace,
    Boss,
    Lip,
    SurfOffset,
    SurfThicken,
    Scale,
    Flex,
    SurfExtend,
    SurfTrim,
    NetPoints,
    SurfIntersect,
    CurvePoints,
    CurveEquation,
    CurveProject,
    CurveCombine,
    CurveIso,
    Comb,
    Joins,
    SurfSheet,
    SurfFill,
    SurfSkin,
    SurfCoons,
    SurfGordon,
    SurfBlend,
    SurfMatch,
    ClearCurves,
    LevelOfDetail,
    Guide,
    Shortcuts,
    Report,
    Copy,
    Cut,
    Paste,
    CloseProject,
    NextProject,
    PreviousProject,
    ToggleProps,
}

/// Every command: what the menu calls it, and words it is also found by.
pub(super) const COMMANDS: &[(Cmd, &str, &str)] = &[
    (Cmd::OpenProject, "File > Open project…", "aç proje"),
    (Cmd::Save, "File > Save", "kaydet"),
    (Cmd::SaveAs, "File > Save as…", "farklı kaydet"),
    (
        Cmd::Templates,
        "File > Templates…",
        "template start şablon başlangıç antet",
    ),
    (
        Cmd::Revisions,
        "File > Revisions…",
        "revizyon sürüm geçmiş karşılaştır pdm",
    ),
    (
        Cmd::Team,
        "File > Working together…",
        "team share lock approval review comments ekip paylaş kilit onay inceleme yorum",
    ),
    (
        Cmd::Comment,
        "View > Comment on the model…",
        "note markup redline yorum işaretle not düş",
    ),
    (
        Cmd::Record,
        "Plugins > Record a macro",
        "macro makro kaydet tekrar otomasyon repeat",
    ),
    (
        Cmd::Macros,
        "Plugins > Macros…",
        "macro makro oynat tekrar otomasyon play repeat automate",
    ),
    (
        Cmd::PlayAgain,
        "Plugins > Play the last macro again",
        "macro makro yinele oynat repeat",
    ),
    (
        Cmd::ManyFiles,
        "File > Many files at once…",
        "batch convert toplu dönüştür çevir klasör folder dosyalar otomasyon",
    ),
    (
        Cmd::Plugins,
        "Plugins > Plugin manager…",
        "eklenti python betik",
    ),
    (
        Cmd::Looks,
        "Modify > Paint and finish…",
        "renk boya kaplama görünüş malzeme doku resim çıkartma etiket cam metal ahşap color appearance decal texture material",
    ),
    (
        Cmd::SeeThrough,
        "View > See through",
        "saydam şeffaf transparent cam",
    ),
    (
        Cmd::Render,
        "View > Render…",
        "render görsel fotoğraf ışın izleme png",
    ),
    (
        Cmd::Film,
        "View > Make a film…",
        "film video animasyon canlandırma dönen patlatma hareket gif mp4 avi animation turntable",
    ),
    (
        Cmd::Mold,
        "Modify > Mold…",
        "kalıp maça dişi ayırma çizgisi core cavity",
    ),
    (Cmd::New, "File > New", "yeni temizle"),
    (
        Cmd::CloseProject,
        "File > Close project",
        "close tab kapat sekme",
    ),
    (
        Cmd::NextProject,
        "View > Next project",
        "tab sekme sonraki",
    ),
    (
        Cmd::PreviousProject,
        "View > Previous project",
        "tab sekme önceki",
    ),
    (
        Cmd::Import,
        "File > Import STEP / IGES / SAT / Parasolid / JT / STL / OBJ / 3MF / DXF / DWG / SVG…",
        "içe aktar dosya",
    ),
    (
        Cmd::ExportStep,
        "File > Export > Export STEP…",
        "dışa aktar",
    ),
    (
        Cmd::ExportIges,
        "File > Export > Export IGES…",
        "dışa aktar",
    ),
    (
        Cmd::ExportSat,
        "File > Export > Export SAT…",
        "dışa aktar acis",
    ),
    (
        Cmd::ExportStl,
        "File > Export > Export STL…",
        "dışa aktar mesh 3d baskı",
    ),
    (
        Cmd::ExportObj,
        "File > Export > Export OBJ…",
        "dışa aktar mesh",
    ),
    (
        Cmd::Export3mf,
        "File > Export > Export 3MF…",
        "dışa aktar 3d baskı",
    ),
    (
        Cmd::ExportGlb,
        "File > Export > Export glTF (.glb)…",
        "dışa aktar web",
    ),
    (
        Cmd::ExportPdf3d,
        "File > Export > Export 3D PDF…",
        "dışa aktar pdf u3d acrobat 3d",
    ),
    (
        Cmd::ExportPage,
        "File > Export > Web page…",
        "dışa aktar web sayfası tarayıcı görüntüleyici paylaş html viewer browser share",
    ),
    (
        Cmd::ExportDrawing,
        "File > Export drawing (PDF / SVG / DXF / DWG)…",
        "teknik resim çizim tolerans pdf",
    ),
    (
        Cmd::PrintDrawing,
        "File > Print drawing…",
        "yazdır bas çıktı yazıcı plotter kağıt teknik resim",
    ),
    (
        Cmd::CheckDrawing,
        "File > Check drawing",
        "teknik resim denetle kontrol eksik ölçü çakışan",
    ),
    (Cmd::Undo, "Edit > Undo", "geri al"),
    (Cmd::Redo, "Edit > Redo", "yinele ileri al"),
    (
        Cmd::Again,
        "Edit > Repeat the last command",
        "son komutu tekrarla",
    ),
    (Cmd::Duplicate, "Edit > Duplicate", "çoğalt kopyala"),
    (Cmd::Copy, "Edit > Copy", "clipboard kopyala pano"),
    (Cmd::Cut, "Edit > Cut", "clipboard kes pano"),
    (Cmd::Paste, "Edit > Paste", "clipboard yapıştır pano"),
    (Cmd::Delete, "Edit > Delete", "sil"),
    (
        Cmd::Parameters,
        "Edit > Parameters…",
        "parametre değişken denklem ifade",
    ),
    (
        Cmd::Family,
        "Edit > Part family…",
        "parça ailesi tablo tasarım tablosu yapılandırma cıvata excel csv design table",
    ),
    (Cmd::AddBox, "Create > Box", "kutu prizma"),
    (Cmd::AddCylinder, "Create > Cylinder", "silindir"),
    (Cmd::AddSphere, "Create > Sphere", "küre"),
    (Cmd::AddCone, "Create > Cone", "koni"),
    (Cmd::AddTorus, "Create > Torus", "simit halka"),
    (
        Cmd::Freeform,
        "Create > Freeform…",
        "serbest biçim kafes yontma organik alt bölme çek sculpt subd subdivision t-spline organic cage form",
    ),
    (
        Cmd::SketchXy,
        "Create > Sketch on plane > XY (top)",
        "çizim taslak üst",
    ),
    (
        Cmd::SketchXz,
        "Create > Sketch on plane > XZ (front)",
        "çizim taslak ön",
    ),
    (
        Cmd::SketchYz,
        "Create > Sketch on plane > YZ (right)",
        "çizim taslak sağ",
    ),
    (
        Cmd::Reference,
        "Create > Reference geometry…",
        "referans düzlem eksen nokta",
    ),
    (
        Cmd::StandardPart,
        "Create > Standard part…",
        "standart parça kütüphane cıvata somun pul vida bağlantı elemanı",
    ),
    (
        Cmd::Gears,
        "Create > Gears…",
        "dişli çark düz helisel çift helis iç dişli kremayer konik sonsuz vida modül diş redüktör gear spur helical ring rack bevel worm",
    ),
    (
        Cmd::Changes,
        "Analysis > Compare shapes…",
        "karşılaştır fark sürüm revizyon değişiklik geometri compare diff revision changed faces",
    ),
    (
        Cmd::Chain,
        "Analysis > Tolerance chain…",
        "tolerans zinciri analizi yığılma boşluk montaj en kötü durum istatistik stack up gap worst case rss",
    ),
    (
        Cmd::MachineElement,
        "Create > Machine element…",
        "makine elemanı rulman kama segman emniyet halkası pim keçe yatak bearing key circlip snap ring dowel seal",
    ),
    (
        Cmd::Move,
        "Modify > Move / rotate",
        "taşı döndür çevir kaydır konum gizmo",
    ),
    (Cmd::Pattern, "Modify > Pattern…", "desen çoğalt dizi"),
    (
        Cmd::FeaturePattern,
        "Modify > Feature pattern…",
        "özellik desen ayna simetri delik dizi dairesel doğrusal",
    ),
    (Cmd::Shell, "Modify > Shell…", "kabuk oy et kalınlığı"),
    (
        Cmd::Lattice,
        "Modify > Lattice filling…",
        "örgü dolgu kafes petek gyroid infill honeycomb strut lighten hafiflet 3d baskı",
    ),
    (Cmd::Fillet, "Modify > Fillet edge…", "yuvarla radyüs kenar"),
    (Cmd::Chamfer, "Modify > Chamfer edge…", "pah kenar"),
    (
        Cmd::RoundCorner,
        "Modify > Round corner…",
        "köşe harman yuvarla",
    ),
    (
        Cmd::FullRound,
        "Modify > Full round",
        "tam yuvarla kaburga sırt üç yüz full round fillet rim",
    ),
    (
        Cmd::SketchCut,
        "Modify > Sketch on face (cut)…",
        "cep kes yüz çizim",
    ),
    (
        Cmd::SketchBoss,
        "Modify > Sketch on face (boss)…",
        "çıkıntı yüz çizim",
    ),
    (
        Cmd::SketchSplit,
        "Modify > Sketch on face (split faces)…",
        "yüz böl ayırma çizgisi split line imprint project",
    ),
    (
        Cmd::Hole,
        "Modify > Hole…",
        "delik vida diş havşa kılavuz cıvata",
    ),
    (
        Cmd::Mirror,
        "Modify > Mirror…",
        "ayna simetri birleştir yüz",
    ),
    (
        Cmd::MirrorX,
        "Modify > Mirror copy > across YZ (flip X)",
        "ayna simetri",
    ),
    (
        Cmd::MirrorY,
        "Modify > Mirror copy > across XZ (flip Y)",
        "ayna simetri",
    ),
    (
        Cmd::MirrorZ,
        "Modify > Mirror copy > across XY (flip Z)",
        "ayna simetri",
    ),
    (Cmd::Boolean, "Modify > Boolean…", "birleştir çıkar kesişim"),
    (Cmd::Split, "Modify > Split body…", "böl ayır kes düzlem"),
    (
        Cmd::SplitFaces,
        "Modify > Split faces…",
        "yüz böl ayır ayırma çizgisi düzlem split line imprint",
    ),
    (
        Cmd::Unify,
        "Modify > Merge faces on one surface",
        "yüz birleştir sadeleştir düzlem aynı yüzey",
    ),
    (
        Cmd::MeshToSolid,
        "Modify > Mesh to solid",
        "ağ stl katı dönüştür düzlem silindir tanı",
    ),
    (
        Cmd::ScanFaces,
        "Modify > Faces of a scan…",
        "tarama yüzey tanı düzlem silindir delik çap ağ katı eksen hizala kesit taslak reverse engineering tersine mühendislik regions segmentation mesh align section sketch",
    ),
    (
        Cmd::Scans,
        "Modify > Scans…",
        "tarama nokta bulutu tarayıcı ağ hizala birleştir point cloud scanner e57 ply align registration reverse engineering tersine mühendislik",
    ),
    (
        Cmd::Sweep,
        "Create > Sweep along a curve…",
        "süpür yol boyunca kesit yasa adaptive sweep law",
    ),
    (
        Cmd::Loft,
        "Create > Loft through sections…",
        "loft kesit geçiş kare daire yüzey katı",
    ),
    (
        Cmd::Knit,
        "Create > Surface tools > Knit and heal…",
        "onar iyileştir boşluk delik kapat heal gap sew repair dik ör yüzey katı birleştir kapat",
    ),
    (
        Cmd::Roughing,
        "CAM > 2.5D roughing…",
        "kaba işleme frezeleme g-code",
    ),
    (
        Cmd::Finishing25,
        "CAM > 2.5D finishing…",
        "bitirme duvar taban cep frezeleme g-code",
    ),
    (
        Cmd::Finishing,
        "CAM > 3-axis finishing…",
        "bitirme işleme frezeleme g-code",
    ),
    (
        Cmd::Drilling,
        "CAM > Drilling…",
        "delme delik matkap çevrim g-code",
    ),
    (
        Cmd::Thread,
        "Modify > Thread",
        "diş vida somun metrik helis kılavuz",
    ),
    (
        Cmd::SimulateStock,
        "CAM > Simulate stock…",
        "stok simülasyonu kalan malzeme oyuk çarpma takım yolu doğrulama",
    ),
    (
        Cmd::Fea,
        "Analysis > Strength study…",
        "fea finite element stress static modal buckling fatigue sonlu eleman gerilme analiz frekans dayanım yorulma burkulma",
    ),
    (Cmd::FitAll, "View > Fit all", "sığdır görünüm"),
    (Cmd::Isometric, "View > Isometric", "izometrik görünüm"),
    (Cmd::Front, "View > Front", "ön görünüm"),
    (Cmd::Right, "View > Right", "sağ görünüm"),
    (Cmd::Top, "View > Top", "üst görünüm"),
    (
        Cmd::Orthographic,
        "View > Orthographic",
        "dik izdüşüm perspektif",
    ),
    (Cmd::ShadedFaces, "View > Shaded faces", "gölgeli yüzler"),
    (Cmd::Edges, "View > Edges", "kenarlar"),
    (Cmd::Grid, "View > Grid", "ızgara"),
    (
        Cmd::Pmi,
        "View > PMI (annotations)",
        "ölçü tolerans açıklama",
    ),
    (Cmd::PmiList, "View > PMI list", "ölçü tolerans liste"),
    (
        Cmd::Tolerances,
        "View > Dimensions and tolerances…",
        "ölçü tolerans datum referans geometrik çerçeve pmi gdt pürüzlülük not",
    ),
    (
        Cmd::Bom,
        "Assembly > Bill of materials",
        "malzeme listesi bom",
    ),
    (
        Cmd::Component,
        "Assembly > Make a component",
        "bileşen parça alt montaj grup kopya örnek",
    ),
    (
        Cmd::InsertPart,
        "Assembly > Insert a part file…",
        "parça dosyası ekle bağlı dosya bileşen nbx",
    ),
    (
        Cmd::EditInPlace,
        "Assembly > Edit in place",
        "yerinde düzenle bileşen aç montaj içinde",
    ),
    (
        Cmd::Rules,
        "Analysis > Rules…",
        "kural denetim kontrol et kalınlığı duvar ağırlık boşluk check wall thickness knowledge",
    ),
    (
        Cmd::Moving,
        "Assembly > Motion simulation…",
        "",
    ),
    (
        Cmd::CutParts,
        "Assembly > Cut through parts…",
        "montajda kes delik del matkap boydan boya parçaları drill assembly cut",
    ),
    (
        Cmd::Interference,
        "Assembly > Interference check",
        "girişim çakışma kontrol",
    ),
    (Cmd::Zebra, "Analysis > Zebra stripes", "zebra süreklilik"),
    (
        Cmd::AnalysisOff,
        "Analysis > Surface analysis > Off",
        "analiz kapat",
    ),
    (
        Cmd::Gaussian,
        "Analysis > Surface analysis > Gaussian curvature",
        "eğrilik gauss",
    ),
    (
        Cmd::Mean,
        "Analysis > Surface analysis > Mean curvature",
        "eğrilik ortalama",
    ),
    (
        Cmd::Draft,
        "Analysis > Surface analysis > Draft",
        "kalıp çekme açısı",
    ),
    (
        Cmd::Comb,
        "Analysis > Curvature comb",
        "eğrilik tarağı porcupine",
    ),
    (
        Cmd::Joins,
        "Analysis > Check joins…",
        "süreklilik birleşim g1 g2 g3 teğet continuity",
    ),
    (Cmd::Section, "Analysis > Section plane", "kesit düzlem"),
    (Cmd::SelectFaces, "View > Select faces", "yüz seç"),
    (Cmd::Measure, "Analysis > Measure", "ölç mesafe açı"),
    (Cmd::SelectEdges, "View > Select edges", "kenar seç"),
    (
        Cmd::EdgesLike,
        "View > All edges like it",
        "benzer kenarlar aynı delik çap seç",
    ),
    (
        Cmd::Halo,
        "View > Commands round the pointer",
        "halka menü imleç hızlı radial marking",
    ),
    (Cmd::About, "Help > About Nurbix", "hakkında sürüm"),
    (
        Cmd::RepairMesh,
        "Modify > Repair mesh",
        "ağ onar delik doldur mesh stl",
    ),
    (
        Cmd::SmoothMesh,
        "Modify > Smooth mesh",
        "ağ yumuşat taubin mesh",
    ),
    (
        Cmd::Deviation,
        "Analysis > Deviation from a scan…",
        "sapma tarama nokta bulutu renk haritası ölçüm",
    ),
    (
        Cmd::Relief,
        "Create > Relief from image…",
        "kabartma litofan resim yükseklik haritası",
    ),
    (
        Cmd::Minkowski,
        "Modify > Minkowski sum…",
        "minkowski yuvarlat büyüt",
    ),
    (
        Cmd::Cut2d,
        "CAM > 2D cutting (router, laser, plasma, knife)…",
        "lazer plazma router bıçak kesim",
    ),
    (Cmd::VCarve, "CAM > V-carve…", "v oyma gravür yazı"),
    (Cmd::OpenGcode, "CAM > Open G-code…", "g-code oku görüntüle"),
    (
        Cmd::Nesting,
        "CAM > Nesting…",
        "nest sheets plates layout yerleşim yerleştirme sac levha plaka kesim lazer plazma fire",
    ),
    (
        Cmd::MachiningJob,
        "CAM > Machining job…",
        "cam işi sıkma bağlama operasyon kütük setup",
    ),
    (
        Cmd::Turning,
        "CAM > Turning…",
        "torna tornalama mil ayna çubuk diş kanal lathe",
    ),
    (
        Cmd::WireCutting,
        "CAM > Wire cutting…",
        "tel erozyon kesme wire edm spark kalıp zımba açılı konik",
    ),
    (
        Cmd::ToolLibrary,
        "CAM > Tool library…",
        "takım kütüphanesi freze",
    ),
    (
        Cmd::CuttingData,
        "CAM > Cutting data…",
        "speeds and feeds rpm chip load kesme hızı devir ilerleme hesaplama malzeme güç tork",
    ),
    (
        Cmd::Controllers,
        "CAM > Controllers…",
        "post processor postprocessor g-code dialect kontrol ünitesi son işlemci siemens sinumerik heidenhain fanuc",
    ),
    (
        Cmd::SaveJob,
        "CAM > Save job G-code…",
        "iş kaydet takım değişimi",
    ),
    (
        Cmd::Settings,
        "Edit > Settings…",
        "ayarlar tema renk ölçek dil",
    ),
    (
        Cmd::ToggleTheme,
        "View > Light / dark theme",
        "tema açık koyu",
    ),
    (Cmd::ToggleTree, "View > Model tree", "ağaç panel model sol"),
    (
        Cmd::Mate,
        "Assembly > Mate…",
        "bağla montaj ilişki menteşe kızak eksen yüz joint",
    ),
    (
        Cmd::ReleaseMate,
        "Assembly > Release mates",
        "bağ çöz montaj ayır",
    ),
    (
        Cmd::Explode,
        "Assembly > Exploded view",
        "patlatılmış görünüm montaj",
    ),
    (Cmd::SheetMetal, "Create > Sheet metal > Base with flanges", "sac metal büküm"),
    (
        Cmd::SheetFromSketch,
        "Create > Sheet metal > Base from sketch",
        "sac metal eskiz",
    ),
    (
        Cmd::ToSheet,
        "Create > Sheet metal > Solid to sheet metal…",
        "sac katı çevir dönüştür büküm kutu tava convert rip",
    ),
    (
        Cmd::LoftedSheet,
        "Create > Sheet metal > Sheet between outlines…",
        "sac profil arası huni kare yuvarlak geçiş lofted bend transition hopper",
    ),
    (
        Cmd::Pipes,
        "Create > Pipes…",
        "boru tesisat hat dirsek te redüksiyon flanş büküm pipe piping tube elbow tee flange routing DN",
    ),
    (
        Cmd::Hose,
        "Create > Hose…",
        "hortum hidrolik rakor kelepçe esnek boru hose hydraulic fitting clamp flexible bend radius",
    ),
    (
        Cmd::Harness,
        "Create > Cable harness…",
        "kablo demeti tesisatı konnektör tel listesi soket pano cable wire harness loom connector wiring bundle formboard",
    ),
    (
        Cmd::Skeleton,
        "Create > Frames > Lines for a frame…",
        "iskelet çizgi çerçeve kafes kiriş makas profil şase skeleton truss cage",
    ),
    (
        Cmd::Frame,
        "Create > Frames > Frame of members…",
        "kaynaklı konstrüksiyon profil çelik boru kutu şase çerçeve weldment structural member beam tube",
    ),
    (
        Cmd::Gussets,
        "Create > Frames > Gusset plates…",
        "köşe levhası bayrak takviye üçgen plaka kaynak gusset rib plate corner",
    ),
    (
        Cmd::EndPlates,
        "Create > Frames > End plates and feet…",
        "uç kapağı taban plakası ayak ankraj kapak tapa end cap base plate foot plug",
    ),
    (
        Cmd::WeldBeads,
        "Create > Frames > Weld beads…",
        "kaynak dikişi köşe kaynağı punta weld bead fillet seam",
    ),
    (
        Cmd::CuttingPlan,
        "Create > Frames > Cutting plan…",
        "kesim planı boy kesme stok testere fire çubuk cut list bar nesting saw stock kerf optimize",
    ),
    (
        Cmd::EdgeWall,
        "Create > Sheet metal > Wall on an edge…",
        "sac flanş kenar büküm hem katlama edge flange",
    ),
    (
        Cmd::BendLine,
        "Create > Sheet metal > Bend along a line…",
        "sac çizgi büküm basamak jog sketched bend offset",
    ),
    (
        Cmd::SheetTabs,
        "Create > Sheet metal > Tabs and slots…",
        "sac tırnak yuva kaynak tab slot",
    ),
    (
        Cmd::PunchForm,
        "Create > Sheet metal > Punched form…",
        "sac form panjur kabartma köprü yaka boğaz çökertme louver emboss dimple lance bead",
    ),
    (
        Cmd::FlatPattern,
        "Create > Sheet metal > Flat pattern",
        "sac açınım unfold aç dxf lazer büküm",
    ),
    (
        Cmd::Scale,
        "Modify > Scale…",
        "ölçekle büyüt küçült boyut",
    ),
    (
        Cmd::Flex,
        "Modify > Bend, twist, taper, stretch…",
        "bük bur daralt uzat esnet flex deform konik",
    ),
    (
        Cmd::MoveFace,
        "Modify > Move face…",
        "yüz taşı doğrudan düzenle",
    ),
    (
        Cmd::DraftFaces,
        "Modify > Draft faces…",
        "yüz eğim çekme açısı kalıp",
    ),
    (
        Cmd::DeleteFace,
        "Modify > Delete face",
        "yüz sil delik kapat",
    ),
    (
        Cmd::OwnFeature,
        "Modify > Own feature…",
        "kendi özellik kullanıcı tanımlı yerleştir standoff keyhole oring feature library udf powercopy",
    ),
    (
        Cmd::MakeFeature,
        "Edit > Make a feature…",
        "özellik yap kaydet kullanıcı tanımlı udf powercopy save feature",
    ),
    (Cmd::Boss, "Modify > Boss…", "vida yuvası çıkıntı plastik"),
    (
        Cmd::Lip,
        "Modify > Lip / groove…",
        "dudak kanal plastik kapak",
    ),
    (
        Cmd::SurfOffset,
        "Create > Surface tools > Offset surface…",
        "yüzey öteleme",
    ),
    (
        Cmd::SurfThicken,
        "Create > Surface tools > Thicken…",
        "yüzey kalınlaştır",
    ),
    (
        Cmd::SurfExtend,
        "Create > Surface tools > Extend at selected edge…",
        "yüzey uzat",
    ),
    (
        Cmd::NetPoints,
        "Create > Surface tools > Shape by control points…",
        "kontrol noktası ağ şekil biçim serbest çek sculpt control point net freeform",
    ),
    (
        Cmd::SurfTrim,
        "Create > Surface tools > Trim with body…",
        "yüzey kırp trim split cut join yüzeyle eğriyle kes böl",
    ),
    (
        Cmd::SurfIntersect,
        "Create > Curves in space > Intersection curves…",
        "kesişim eğrisi",
    ),
    (
        Cmd::CurvePoints,
        "Create > Curves in space > Spline through points…",
        "3b uzay eğrisi nokta kılavuz",
    ),
    (
        Cmd::CurveEquation,
        "Create > Curves in space > Equation curve…",
        "denklem formül eğri helis sarmal spiral dalga evolvent sikloid formula helix involute",
    ),
    (
        Cmd::CurveProject,
        "Create > Curves in space > Project curves onto body…",
        "izdüşüm eğri yüze yansıt",
    ),
    (
        Cmd::CurveCombine,
        "Create > Curves in space > Combine two views…",
        "birleşik eğri iki görünüş",
    ),
    (
        Cmd::CurveIso,
        "Create > Curves in space > Curve on a face…",
        "izoparametrik yüz eğrisi u v",
    ),
    (
        Cmd::SurfSheet,
        "Create > Surface from curves > Extrude curves…",
        "eğriden yüzey katı uzat çekme kam profil solid",
    ),
    (
        Cmd::SurfFill,
        "Create > Surface from curves > Fill a loop of curves…",
        "yüzey doldur yama",
    ),
    (
        Cmd::SurfSkin,
        "Create > Surface from curves > Skin through curves (in order)",
        "yüzey loft kaplama",
    ),
    (
        Cmd::SurfCoons,
        "Create > Surface from curves > Coons patch (4 boundary curves)",
        "yüzey yama",
    ),
    (
        Cmd::SurfGordon,
        "Create > Surface from curves > Gordon surface (curve network)",
        "yüzey ağ",
    ),
    (
        Cmd::SurfBlend,
        "Create > Surface from curves > Blend between 2 picked edges…",
        "yüzey geçiş harman",
    ),
    (
        Cmd::SurfMatch,
        "Create > Surface from curves > Match 1st picked surface edge to the 2nd…",
        "yüzey eşle",
    ),
    (
        Cmd::ClearCurves,
        "Create > Surface from curves > Clear picked curves",
        "eğri temizle",
    ),
    (
        Cmd::LevelOfDetail,
        "View > Level of detail and culling",
        "detay seviyesi hız",
    ),
    (Cmd::Guide, "Help > User guide", "kılavuz yardım"),
    (
        Cmd::Shortcuts,
        "Help > Keyboard shortcuts",
        "klavye kısayol",
    ),
    (Cmd::Report, "Help > Report a problem…", "sorun bildir hata"),
    (
        Cmd::ToggleProps,
        "View > Properties panel",
        "özellikler panel sağ",
    ),
];

/// Lower case, Turkish dotted and dotless i alike, for matching.
fn fold(s: &str) -> String {
    s.chars()
        .flat_map(char::to_lowercase)
        .map(|c| match c {
            'ı' => 'i',
            'ş' => 's',
            'ğ' => 'g',
            'ü' => 'u',
            'ö' => 'o',
            'ç' => 'c',
            c => c,
        })
        .filter(|c| *c != '\u{307}')
        .collect()
}

/// The commands a query finds, best first: every word of the query in the command's name or
/// words; names that start a word with the query's first word before the rest.
pub(super) fn search(query: &str) -> Vec<Cmd> {
    let words: Vec<String> = fold(query).split_whitespace().map(String::from).collect();
    let mut found: Vec<(bool, usize, Cmd)> = COMMANDS
        .iter()
        .enumerate()
        .filter_map(|(i, (cmd, name, extra))| {
            // the name as shown (in the chosen language) and the English one both find it
            let shown = fold(&crate::i18n::tr_path(name));
            let name = fold(name);
            let hay = format!("{name} {shown} {}", fold(extra));
            words.iter().all(|w| hay.contains(w.as_str())).then(|| {
                let leading = words.first().is_some_and(|w| {
                    [&name, &shown].iter().any(|n| {
                        n.split(|c: char| !c.is_alphanumeric())
                            .any(|part| part.starts_with(w.as_str()))
                    })
                });
                (!leading, i, *cmd)
            })
        })
        .collect();
    found.sort_by_key(|&(later, i, _)| (later, i));
    found.into_iter().map(|(.., c)| c).collect()
}

/// The keys commands come with; Help > Keyboard shortcuts changes them.
const FIRST_KEYS: &[(Cmd, &str)] = &[
    (Cmd::OpenProject, "Ctrl+O"),
    (Cmd::New, "Ctrl+N"),
    (Cmd::CloseProject, "Ctrl+W"),
    (Cmd::NextProject, "Ctrl+Tab"),
    (Cmd::PreviousProject, "Ctrl+Shift+Tab"),
    (Cmd::Save, "Ctrl+S"),
    (Cmd::PrintDrawing, "Ctrl+P"),
    (Cmd::Undo, "Ctrl+Z"),
    (Cmd::Redo, "Ctrl+Shift+Z"),
    (Cmd::Duplicate, "Ctrl+D"),
    (Cmd::Delete, "Del"),
    (Cmd::Move, "T"),
    (Cmd::FitAll, "F"),
    (Cmd::Isometric, "0"),
    (Cmd::Front, "1"),
    (Cmd::Right, "3"),
    (Cmd::Top, "7"),
    (Cmd::SelectFaces, "F2"),
    (Cmd::Measure, "M"),
    (Cmd::SelectEdges, "E"),
    (Cmd::Again, "F4"),
    (Cmd::Halo, "Space"),
];

/// Keys that run a command beside its own, for as long as those are the ones it came with.
const MORE_KEYS: &[(Cmd, &str)] = &[
    (Cmd::Redo, "Ctrl+Y"),
    (Cmd::NextProject, "Ctrl+PageDown"),
    (Cmd::PreviousProject, "Ctrl+PageUp"),
    #[cfg(target_os = "macos")]
    (Cmd::Delete, "Backspace"),
];

/// The name a command's keys are kept under.
pub(super) fn key_id(c: Cmd) -> String {
    format!("{c:?}")
}

/// The keys the command comes with.
pub(super) fn first_keys(c: Cmd) -> Option<Keys> {
    let k = FIRST_KEYS.iter().find(|k| k.0 == c)?;
    Keys::parse(k.1)
}

/// The command's keys now.
pub(super) fn cmd_keys(c: Cmd) -> Option<Keys> {
    crate::keys::of(&key_id(c), first_keys(c))
}

/// The buttons of a 3D mouse that come with a command, by their numbers in [`crate::puck`].
const FIRST_BUTTONS: &[(u8, Cmd)] = &[
    (1, Cmd::Halo),
    (2, Cmd::FitAll),
    (3, Cmd::Top),
    (5, Cmd::Right),
    (6, Cmd::Front),
    (11, Cmd::Isometric),
];

/// The command button `n` of a 3D mouse came with.
pub(super) fn first_of_button(n: u8) -> Option<Cmd> {
    FIRST_BUTTONS.iter().find(|b| b.0 == n).map(|b| b.1)
}

/// The command it runs.
pub(super) fn cmd_of_button(n: u8) -> Option<Cmd> {
    match crate::puck::given(n) {
        Some(id) => COMMANDS.iter().map(|e| e.0).find(|c| key_id(*c) == id),
        None => first_of_button(n),
    }
}

/// The command the keys pressed run.
pub(super) fn cmd_of_keys(k: Keys) -> Option<Cmd> {
    let own: Vec<(Cmd, Keys)> = COMMANDS
        .iter()
        .filter_map(|e| Some((e.0, cmd_keys(e.0)?)))
        .collect();
    let more = MORE_KEYS
        .iter()
        .filter(|m| !crate::keys::changed(&key_id(m.0)))
        .filter_map(|m| Some((m.0, Keys::parse(m.1)?)));
    crate::keys::find(k, own.iter().copied()).or_else(|| crate::keys::find(k, more))
}

/// Whether Edit > Repeat the last command goes back to it (not to what is undone, looked at
/// from another side or saved in between).
fn repeats(c: Cmd) -> bool {
    !matches!(
        c,
        Cmd::Again
            | Cmd::Halo
            | Cmd::EdgesLike
            | Cmd::Undo
            | Cmd::Redo
            | Cmd::Delete
            | Cmd::New
            | Cmd::OpenProject
            | Cmd::Copy
            | Cmd::Cut
            | Cmd::CloseProject
            | Cmd::NextProject
            | Cmd::PreviousProject
            | Cmd::Save
            | Cmd::SaveAs
            | Cmd::FitAll
            | Cmd::Isometric
            | Cmd::Front
            | Cmd::Right
            | Cmd::Top
            | Cmd::SelectFaces
            | Cmd::SelectEdges
            | Cmd::Settings
            | Cmd::Shortcuts
            | Cmd::Guide
            | Cmd::Report
            | Cmd::About
            | Cmd::ToggleTheme
            | Cmd::ToggleTree
            | Cmd::ToggleProps
    )
}

/// What the command search window holds while open.
#[derive(Default)]
pub(super) struct Palette {
    query: String,
    pick: usize,
}

impl Palette {
    /// Open with `query` typed.
    pub(super) fn with_query(query: String) -> Palette {
        Palette { query, pick: 0 }
    }
}

/// Whether the command reads the bodies' faces and meshes at once (others ask for them where
/// their windows need them).
fn needs_bodies(c: Cmd) -> bool {
    matches!(
        c,
        Cmd::ExportStep
            | Cmd::ExportIges
            | Cmd::ExportSat
            | Cmd::ExportStl
            | Cmd::ExportObj
            | Cmd::Export3mf
            | Cmd::ExportGlb
            | Cmd::ExportPdf3d
            | Cmd::ExportPage
            | Cmd::Duplicate
            | Cmd::Mirror
            | Cmd::MirrorX
            | Cmd::MirrorY
            | Cmd::MirrorZ
            | Cmd::StandardPart
            | Cmd::MachineElement
            | Cmd::Hole
            | Cmd::FeaturePattern
            | Cmd::Split
            | Cmd::SplitFaces
            | Cmd::Unify
            | Cmd::Knit
            | Cmd::FlatPattern
            | Cmd::ToSheet
            | Cmd::EdgeWall
            | Cmd::BendLine
            | Cmd::SheetTabs
            | Cmd::PunchForm
            | Cmd::LoftedSheet
            | Cmd::Lattice
            | Cmd::Gussets
            | Cmd::CutParts
            | Cmd::EndPlates
            | Cmd::WeldBeads
            | Cmd::Loft
            | Cmd::Sweep
            | Cmd::Mold
            | Cmd::Thread
            | Cmd::Boss
            | Cmd::OwnFeature
            | Cmd::MakeFeature
            | Cmd::Lip
            | Cmd::MoveFace
            | Cmd::DraftFaces
            | Cmd::DeleteFace
            | Cmd::FullRound
            | Cmd::SurfOffset
            | Cmd::SurfThicken
            | Cmd::Scale
            | Cmd::Flex
            | Cmd::SurfExtend
            | Cmd::SurfTrim
            | Cmd::NetPoints
            | Cmd::SurfIntersect
            | Cmd::CurveProject
            | Cmd::CurveCombine
            | Cmd::CurveIso
            | Cmd::SurfFill
    )
}

impl NurbixApp {
    /// The planar face picked to sketch on, as the sketch's plane.
    pub(super) fn picked_face_plane(&self) -> Option<SketchPlane> {
        let (id, f) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        super::face_plane(b, self.cache.get(id)?, f)
    }

    /// The face picked to sketch on, its body, and the sketch's plane: for a curved face the one
    /// that touches it where it was clicked.
    fn picked_seat(&self) -> Option<(u64, usize, SketchPlane)> {
        let (id, f) = self.selected_face?;
        if let Some(plane) = self.picked_face_plane() {
            return Some((id, f, plane));
        }
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.as_ref()?;
        let (face, at) = (part.faces.get(f)?, b.world_xform());
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        // (where nothing on it was clicked, its middle)
        let clicked = self.face_hit.map(|p| at.inverse().point(p)).filter(|p| {
            crate::seat::touching(part, f, *p).is_some_and(|(o, _)| (o - *p).length() < 0.01 * size)
        });
        let on = clicked.unwrap_or_else(|| nurbix_brep::naming::face_middle(face));
        let plane = crate::seat::plane_touching(face, on, None)?;
        Some((id, f, crate::seat::carried(&plane, &at)))
    }

    /// Whether the command can run now (the menu greys it out otherwise).
    pub(super) fn cmd_enabled(&self, c: Cmd) -> bool {
        match c {
            Cmd::Undo => !self.undo.is_empty(),
            Cmd::Redo => !self.redo.is_empty(),
            Cmd::Again => self.last_cmd.is_some_and(|c| self.cmd_enabled(c)),
            Cmd::PlayAgain => self.macros.has_last() && !self.work.busy(),
            Cmd::CloseProject => self.has_others() || !self.untouched(),
            Cmd::NextProject | Cmd::PreviousProject => self.has_others(),
            Cmd::Duplicate
            | Cmd::Copy
            | Cmd::Cut
            | Cmd::Delete
            | Cmd::Pattern
            | Cmd::FeaturePattern
            | Cmd::Shell
            | Cmd::Mirror
            | Cmd::MirrorX
            | Cmd::MirrorY
            | Cmd::MirrorZ
            | Cmd::Split
            | Cmd::SplitFaces
            | Cmd::Unify
            | Cmd::MeshToSolid
            | Cmd::ScanFaces
            | Cmd::RepairMesh
            | Cmd::Mold
            | Cmd::FlatPattern
            | Cmd::ToSheet
            | Cmd::SurfOffset
            | Cmd::SurfThicken
            | Cmd::Scale
            | Cmd::Flex
            | Cmd::SurfTrim
            | Cmd::SurfIntersect
            | Cmd::CurveCombine
            | Cmd::Component
            | Cmd::CutParts
            | Cmd::SeeThrough
            | Cmd::SmoothMesh => self.selected.is_some(),
            Cmd::EditInPlace => {
                self.bodies.assembly.open.is_some() || !self.picked_units().0.is_empty()
            }
            // (of a face: all its edges)
            Cmd::Fillet | Cmd::Chamfer => {
                self.selected_edge.is_some() || self.selected_face.is_some()
            }
            Cmd::Thread
            | Cmd::SurfExtend
            | Cmd::EdgesLike
            | Cmd::EdgeWall
            | Cmd::BendLine
            | Cmd::SheetTabs => self.selected_edge.is_some(),
            Cmd::MoveFace
            | Cmd::DraftFaces
            | Cmd::DeleteFace
            | Cmd::FullRound
            | Cmd::Boss
            | Cmd::PunchForm
            | Cmd::Lip
            | Cmd::CurveIso => self.selected_face.is_some(),
            Cmd::ReleaseMate => self
                .selected
                .and_then(|id| self.bodies.iter().find(|b| b.id == id))
                .is_some_and(|b| {
                    let within = |m| crate::model::within_one(&self.bodies, b, m);
                    !b.mates.iter().all(within)
                }),
            Cmd::SheetFromSketch => self
                .selected
                .and_then(|id| self.bodies.iter().find(|b| b.id == id))
                .is_some_and(|b| matches!(b.geom, Geometry::Sketch { .. })),
            Cmd::Lattice => self.can_infill(),
            Cmd::Looks => !self.bodies.is_empty(),
            Cmd::LoftedSheet => self.outlines(None).len() >= 2 || self.selected_face.is_some(),
            Cmd::SurfSkin => self.curves.len() >= 2,
            Cmd::SurfCoons => self.curves.len() == 4,
            Cmd::SurfGordon => self.curves.len() >= 4,
            Cmd::SurfFill | Cmd::ClearCurves => !self.curves.is_empty(),
            Cmd::SurfSheet => {
                let part = |id| self.cache.get(id)?.part.as_ref();
                !self.curves.is_empty() || self.selected.and_then(part).is_some_and(|p| p.is_wire())
            }
            Cmd::CurveProject => !self.curves.is_empty() && self.selected.is_some(),
            Cmd::SurfBlend | Cmd::SurfMatch => {
                self.curves.len() == 2 && self.curves.iter().all(|c| c.source.is_some())
            }
            Cmd::RoundCorner => self.selected_corner.is_some(),
            Cmd::SketchCut | Cmd::SketchBoss | Cmd::SketchSplit => self.picked_seat().is_some(),
            Cmd::Hole => self.picked_face_plane().is_some(),
            Cmd::PrintDrawing | Cmd::CheckDrawing => self.bodies.iter().any(|b| b.visible),
            _ => true,
        }
    }

    /// Whether a command that switches something on and off has it on (for its button).
    pub(super) fn cmd_on(&self, c: Cmd) -> bool {
        match c {
            Cmd::Orthographic => self.camera.ortho,
            Cmd::ShadedFaces => self.show_faces,
            Cmd::Edges => self.show_edges,
            Cmd::Grid => self.show_grid,
            Cmd::Pmi => self.show_pmi,
            Cmd::Zebra => self.zebra,
            Cmd::Record => self.macros.recording(),
            Cmd::Comb => self.combs.open,
            Cmd::Joins => self.joins.open,
            Cmd::Section => self.section.is_some(),
            Cmd::SelectFaces => self.face_mode,
            Cmd::SelectEdges => self.edge_mode,
            Cmd::Measure => self.measure_mode,
            Cmd::Move => self.mover.on,
            Cmd::Interference => self.interference_open,
            Cmd::CutParts => self.through.is_some(),
            Cmd::Moving => self.moving.open,
            Cmd::Rules => self.rules.open,
            Cmd::Gaussian => self.analysis == Analysis::Gaussian,
            Cmd::Mean => self.analysis == Analysis::Mean,
            Cmd::Draft => self.analysis == Analysis::Draft,
            Cmd::ToggleTree => self.tree_open,
            Cmd::ToggleProps => self.props_open,
            Cmd::Explode => self.explode_open,
            Cmd::LevelOfDetail => self.lod,
            Cmd::PmiList => self.pmi_open,
            Cmd::Tolerances => self.tol_tool.is_some(),
            Cmd::Looks => self.look_tool.is_some(),
            Cmd::SeeThrough => self.seen_through(&self.picked_bodies()),
            Cmd::Bom => self.bom_open,
            Cmd::Family => self.family.open,
            Cmd::OwnFeature => self.own.open,
            Cmd::MakeFeature => self.own.making,
            Cmd::Mate => self.mate_tool.is_some(),
            Cmd::ExportDrawing => self.drawing_open,
            _ => false,
        }
    }

    /// Runs a command as its menu entry does.
    pub(super) fn run_cmd(&mut self, c: Cmd) {
        if !self.cmd_enabled(c) {
            return;
        }
        if repeats(c) {
            self.last_cmd = Some(c);
        }
        if needs_bodies(c) && !self.cache.holds(&self.bodies) {
            if !self.work.inline {
                // once they are built, rather than building them here with the window waiting
                self.when_built(move |app| app.run_cmd(c));
                return;
            }
            crate::model::refresh_cache(&self.bodies, &mut self.cache);
        }
        let add = |app: &mut NurbixApp, g: Geometry| {
            let before = app.bodies.clone();
            app.add(g, [0.0; 3]);
            app.push_undo(before);
        };
        match c {
            Cmd::OpenProject => self.open_project(),
            Cmd::Save => self.save(),
            Cmd::SaveAs => self.save_as(),
            Cmd::Revisions => self.revisions_open = true,
            Cmd::Team => self.team.open = true,
            Cmd::Record => self.record_or_stop(),
            Cmd::Macros => self.macros.open = true,
            Cmd::PlayAgain => self.when_built(Self::play_last),
            Cmd::ManyFiles => self.macros.files.open = true,
            Cmd::Comment => self.begin_comment(),
            Cmd::Templates => self.templates.open = true,
            Cmd::Plugins => self.plugins_open = true,
            Cmd::Render => self.render.open = true,
            Cmd::Film => self.open_film(),
            Cmd::Looks if self.look_tool.is_some() => self.close_looks(),
            Cmd::Looks => self.when_built(Self::open_looks),
            Cmd::SeeThrough => self.toggle_clear(&self.picked_bodies()),
            Cmd::Mold => self.open_mold(),
            Cmd::New => self.leave(Go::New),
            Cmd::CloseProject => self.close_project(),
            Cmd::NextProject => self.turn_tabs(true),
            Cmd::PreviousProject => self.turn_tabs(false),
            Cmd::Import => self.import(),
            Cmd::ExportStep => self.export_cad(Cad::Step),
            Cmd::ExportIges => self.export_cad(Cad::Iges),
            Cmd::ExportSat => self.export_cad(Cad::Sat),
            Cmd::ExportStl => self.export(false),
            Cmd::ExportObj => self.export(true),
            Cmd::Export3mf => self.export_3mf(),
            Cmd::ExportGlb => self.export_glb(),
            Cmd::ExportPdf3d => self.export_pdf3d(),
            Cmd::ExportPage => self.pages.open = true,
            Cmd::ExportDrawing => self.drawing_open = true,
            Cmd::PrintDrawing => self.open_print(),
            Cmd::CheckDrawing => self.check_drawing(),
            Cmd::Undo => self.do_undo(),
            Cmd::Redo => self.do_redo(),
            Cmd::Again => {
                if let Some(c) = self.last_cmd {
                    self.run_cmd(c);
                }
            }
            Cmd::Duplicate => self.duplicate_selected(),
            Cmd::Copy => {
                let ctx = self.work.ctx.clone();
                self.copy_picked(&ctx);
            }
            Cmd::Cut => {
                let ctx = self.work.ctx.clone();
                self.cut_picked(&ctx);
            }
            // (what is on the clipboard comes as an event)
            Cmd::Paste => {
                let ask = egui::ViewportCommand::RequestPaste;
                self.work.ctx.send_viewport_cmd(ask);
            }
            Cmd::Move => self.mover.on = !self.mover.on,
            Cmd::Delete => self.delete_selected(),
            Cmd::Parameters => self.params_open = true,
            Cmd::Family => self.family.open = !self.family.open,
            Cmd::OwnFeature => self.when_built(Self::open_own),
            Cmd::MakeFeature => self.own.making = !self.own.making,
            Cmd::AddBox => add(
                self,
                Geometry::Box {
                    sx: 2.0,
                    sy: 2.0,
                    sz: 2.0,
                },
            ),
            Cmd::AddCylinder => add(self, Geometry::Cylinder { r: 1.0, h: 2.0 }),
            Cmd::AddSphere => add(self, Geometry::Sphere { r: 1.0 }),
            Cmd::AddCone => add(self, Geometry::Cone { r: 1.0, h: 2.0 }),
            Cmd::AddTorus => add(
                self,
                Geometry::Torus {
                    major: 2.0,
                    minor: 0.5,
                },
            ),
            Cmd::SketchXy | Cmd::SketchXz | Cmd::SketchYz => {
                let plane = match c {
                    Cmd::SketchXy => SketchPlane::Xy,
                    Cmd::SketchXz => SketchPlane::Xz,
                    _ => SketchPlane::Yz,
                };
                self.sketch_on(plane);
            }
            Cmd::Reference => self.open_references(),
            Cmd::StandardPart => self.open_standard_part(),
            Cmd::Gears => self.open_gears(),
            Cmd::MachineElement => self.open_element(),
            Cmd::Chain => self.open_chains(),
            Cmd::Changes => self.open_changes(),
            Cmd::Pattern => self.pattern = Some(Default::default()),
            Cmd::Shell => self.shell_dialog = Some(1.0),
            Cmd::Fillet | Cmd::Chamfer => {
                if self.selected_edge.is_some() || self.pick_edges_of_face() {
                    self.round = Some((c == Cmd::Chamfer, 1.0));
                    self.round_bevel = None;
                } else {
                    self.status = tr("This face has no sharp edges").into();
                }
            }
            Cmd::RoundCorner => {
                self.round_corner = true;
                self.round = Some((false, 1.0));
            }
            Cmd::SketchCut | Cmd::SketchBoss | Cmd::SketchSplit => {
                if let Some((id, face, plane)) = self.picked_seat() {
                    // (a curved one takes what is drawn wrapped round it)
                    let round = self.picked_face_plane().is_none();
                    let (op, join) = match c {
                        Cmd::SketchCut if round => (SketchOp::Wrap { depth: 1.0 }, Join::Cut),
                        Cmd::SketchSplit if round => (SketchOp::Wrap { depth: 1.0 }, Join::Split),
                        _ if round => (SketchOp::Wrap { depth: 1.0 }, Join::Boss),
                        Cmd::SketchCut => (SketchOp::Extrude { depth: -5.0 }, Join::Cut),
                        Cmd::SketchSplit => (SketchOp::Curves, Join::Split),
                        _ => (SketchOp::Extrude { depth: 5.0 }, Join::Boss),
                    };
                    let mut data = SketchData::new(plane);
                    let mut levels = Vec::new();
                    if let Some(part) = self.world_part(id) {
                        let world = nurbix_brep::Xform::IDENTITY;
                        let at = plane.frame().o;
                        data.on = crate::seat::on_any(&part, face, at, &world);
                        levels = crate::seat::levels(&data, &world, &part);
                    }
                    let mut session = SketchSession::new(data, None, op).on_target(id, join);
                    session.levels = levels;
                    session.on_round = round;
                    self.sketch = Some(session);
                    self.status = tr(match join {
                        Join::Split if round => "Sketch on a curved face: draw closed outlines (or text) on the face laid out flat, then Finish: they are drawn on it",
                        _ if round => "Sketch on a curved face: draw closed outlines (or text) on the face laid out flat, pick Cut or Boss, then Finish: they are wrapped round it",
                        Join::Split => "Sketch on face: draw the lines to split it along (from edge to edge, or closed), then Finish",
                        _ => "Sketch on face: draw a closed profile, pick Cut or Boss, then Finish",
                    })
                    .into();
                }
            }
            Cmd::Hole => self.open_hole(),
            Cmd::FeaturePattern => self.open_feature_pattern(),
            Cmd::Mirror => self.open_mirror(),
            Cmd::MirrorX => self.mirror_selected([1.0, 0.0, 0.0]),
            Cmd::MirrorY => self.mirror_selected([0.0, 1.0, 0.0]),
            Cmd::MirrorZ => self.mirror_selected([0.0, 0.0, 1.0]),
            Cmd::Boolean => self.bool_dialog = Some((self.selected, None, BoolOp::Subtract)),
            Cmd::Split => self.open_split(false),
            Cmd::SplitFaces => self.open_split(true),
            Cmd::Scale => self.when_built(Self::open_scale),
            Cmd::Flex => self.when_built(Self::open_flex),
            Cmd::Unify => self.unify_selected(),
            Cmd::MeshToSolid => self.mesh_to_solid(),
            Cmd::ScanFaces => self.open_regions(),
            Cmd::Scans => {
                self.scans.open = true;
                self.upload_pending = true;
            }
            Cmd::Knit => self.open_knit(),
            Cmd::NetPoints => self.when_built(Self::open_net_tool),
            Cmd::Loft => self.open_loft(),
            Cmd::Sweep => self.open_sweep(),
            Cmd::Component => self.make_component(),
            Cmd::InsertPart => self.insert_part_file(),
            Cmd::EditInPlace => self.toggle_open_component(),
            Cmd::Roughing => {
                self.cam.open = true;
                if self.cam.op == super::cam::CamOp::Finish {
                    self.cam.op = super::cam::CamOp::Rough;
                }
            }
            Cmd::Finishing25 => {
                self.cam.open = true;
                self.cam.op = super::cam::CamOp::Finish;
            }
            Cmd::Finishing => self.cam.finish_open = true,
            Cmd::Drilling => {
                self.cam.drill_open = true;
                self.drill_find();
            }
            Cmd::SimulateStock => self.sim_run(),
            Cmd::Thread => self.apply_thread(),
            Cmd::Fea => self.fea_open(),
            Cmd::FitAll => self.fit_view(),
            Cmd::Isometric => self.camera.set_iso(),
            Cmd::Front => self.camera.set_front(),
            Cmd::Right => self.camera.set_right(),
            Cmd::Top => self.camera.set_top(),
            Cmd::Orthographic => self.camera.ortho = !self.camera.ortho,
            Cmd::ShadedFaces => self.show_faces = !self.show_faces,
            Cmd::Edges => self.show_edges = !self.show_edges,
            Cmd::Grid => self.show_grid = !self.show_grid,
            Cmd::Pmi => self.show_pmi = !self.show_pmi,
            Cmd::PmiList => self.pmi_open = !self.pmi_open,
            Cmd::Tolerances if self.tol_tool.is_some() => self.close_tolerances(),
            Cmd::Tolerances => self.open_tolerances(),
            Cmd::Bom => self.bom_open = !self.bom_open,
            Cmd::Rules => self.rules.open = !self.rules.open,
            Cmd::Interference => {
                self.interference_open = !self.interference_open;
                self.upload_pending = true;
            }
            Cmd::Zebra => self.zebra = !self.zebra,
            Cmd::Comb => self.combs.open = !self.combs.open,
            Cmd::Joins => self.joins.open = !self.joins.open,
            Cmd::AnalysisOff | Cmd::Gaussian | Cmd::Mean | Cmd::Draft => {
                self.analysis = match c {
                    Cmd::Gaussian => Analysis::Gaussian,
                    Cmd::Mean => Analysis::Mean,
                    Cmd::Draft => Analysis::Draft,
                    _ => Analysis::Off,
                };
                self.upload_pending = true;
            }
            Cmd::Section => {
                self.section = match self.section {
                    Some(_) => None,
                    None => {
                        let (lo, hi) = world_bounds(&self.bodies, &self.cache, true)
                            .unwrap_or((nurbix_nurbs::Vec3::ZERO, nurbix_nurbs::Vec3::ZERO));
                        Some((2, 0.5 * (lo.z + hi.z), false))
                    }
                };
            }
            Cmd::SelectFaces => {
                self.face_mode = !self.face_mode;
                self.selected_face = None;
                self.upload_pending = true;
            }
            Cmd::Measure => {
                self.measure_mode = !self.measure_mode;
                self.measure.clear();
            }
            Cmd::SelectEdges => {
                self.edge_mode = !self.edge_mode;
                self.selected_edge = None;
                self.selected_corner = None;
                self.upload_pending = true;
            }
            Cmd::EdgesLike => self.pick_edges_like(),
            // (asks for the pointer: opened with the next frame's drawing)
            Cmd::Halo => self.halo_asked = true,
            Cmd::About => self.about_open = true,
            Cmd::Guide => self.help.guide_open = true,
            Cmd::Shortcuts => self.help.shortcuts_open = true,
            Cmd::Report => self.help.report_open = true,
            Cmd::LevelOfDetail => self.lod = !self.lod,
            Cmd::Mate => self.open_mate(),
            Cmd::ReleaseMate => self.release_mates(),
            Cmd::Explode => self.toggle_explode(),
            Cmd::SheetMetal => add(
                self,
                Geometry::SheetMetal(nurbix_brep::sheet::SheetMetal::default()),
            ),
            Cmd::SheetFromSketch => self.sheet_from_sketch(),
            Cmd::FlatPattern => self.flat_of_selected(),
            Cmd::ToSheet => self.open_walls(),
            Cmd::LoftedSheet => self.open_lofted(),
            Cmd::Lattice => self.open_infill(),
            Cmd::Skeleton => self.open_skeleton(),
            Cmd::Pipes => self.open_pipes(),
            Cmd::Hose => self.open_hose(),
            Cmd::Harness => self.open_harness(),
            Cmd::Frame => self.when_built(Self::open_frame),
            Cmd::Gussets => self.when_built(Self::open_gussets),
            Cmd::CutParts => self.open_through(),
            Cmd::EndPlates => self.when_built(Self::open_end_plates),
            Cmd::WeldBeads => self.when_built(Self::open_weld),
            Cmd::CuttingPlan => self.open_cutting(),
            Cmd::EdgeWall => self.open_bends(super::bends::Kind::Wall),
            Cmd::BendLine => self.open_bends(super::bends::Kind::Bend),
            Cmd::SheetTabs => self.open_bends(super::bends::Kind::Tabs),
            Cmd::PunchForm => self.open_punch(),
            Cmd::MoveFace => self.open_face_tool(super::faces::FaceToolKind::Move),
            Cmd::DraftFaces => self.open_face_tool(super::faces::FaceToolKind::Draft),
            Cmd::DeleteFace => self.delete_picked_face(),
            Cmd::FullRound => self.when_built(Self::round_picked_face),
            Cmd::Boss => self.open_boss(),
            Cmd::Lip => self.open_lip(),
            Cmd::SurfOffset
            | Cmd::SurfThicken
            | Cmd::SurfExtend
            | Cmd::SurfTrim
            | Cmd::SurfFill
            | Cmd::SurfSkin
            | Cmd::SurfCoons
            | Cmd::SurfGordon
            | Cmd::SurfBlend
            | Cmd::SurfMatch
            | Cmd::ClearCurves => self.surface_cmd(c),
            Cmd::CurveEquation => self.open_equation(None),
            Cmd::SurfIntersect
            | Cmd::CurvePoints
            | Cmd::CurveProject
            | Cmd::CurveCombine
            | Cmd::CurveIso
            | Cmd::SurfSheet => self.wire_cmd(c),
            Cmd::RepairMesh => self.repair_mesh(false),
            Cmd::SmoothMesh => self.repair_mesh(true),
            Cmd::Deviation => self.deviation.open = true,
            Cmd::Relief => self.relief.open = true,
            Cmd::Freeform => self.open_freeform(),
            Cmd::Minkowski => self.minkowski_dialog = Some((self.selected, None)),
            Cmd::Cut2d => self.cut2d.open = true,
            Cmd::Nesting => self.nesting.open = true,
            Cmd::VCarve => self.cut2d.v_open = true,
            Cmd::OpenGcode => {
                self.gview.open = true;
                self.gcode_open_file();
            }
            Cmd::ToolLibrary => self.tools.open = true,
            Cmd::CuttingData => self.speeds.open = true,
            Cmd::Controllers => self.open_controllers(),
            Cmd::MachiningJob => self.open_jobs(),
            Cmd::Turning => self.open_lathe(),
            Cmd::WireCutting => self.open_erode(),
            Cmd::Moving => self.open_moving(),
            Cmd::SaveJob => self.save_job(),
            Cmd::Settings => self.settings_open = true,
            Cmd::ToggleTree => self.tree_open = !self.tree_open,
            Cmd::ToggleProps => self.props_open = !self.props_open,
            Cmd::ToggleTheme => {
                use crate::ui::theme::{Mode, Theme};
                let t = self.theme;
                let mode = if t.mode == Mode::Dark {
                    Mode::Light
                } else {
                    Mode::Dark
                };
                self.theme = Theme::new(mode, t.accent, t.scale);
                self.theme_changed = true;
            }
        }
        self.upload_pending = true;
    }

    /// The command search window (Ctrl+K).
    pub(super) fn palette_ui(&mut self, ctx: &egui::Context) {
        if self.sketch.is_none()
            && self.palette.is_none()
            && !crate::keys::waiting()
            && ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::K))
        {
            self.palette = Some(Palette::default());
        }
        let Some(mut p) = self.palette.take() else {
            return;
        };
        // the keys that move the pick and run it come before the text field takes them
        let (down, up, enter, esc) = ctx.input_mut(|i| {
            (
                i.consume_key(Modifiers::NONE, Key::ArrowDown),
                i.consume_key(Modifiers::NONE, Key::ArrowUp),
                i.consume_key(Modifiers::NONE, Key::Enter),
                i.consume_key(Modifiers::NONE, Key::Escape),
            )
        });
        let found = search(&p.query);
        // (macros by their names, after the commands)
        let macros = self.macros.like(&p.query);
        let all = found.len() + macros.len();
        // the pick moves over the commands that can run now
        let ok: Vec<usize> = (0..all)
            .filter(|&i| found.get(i).is_none_or(|c| self.cmd_enabled(*c)))
            .collect();
        if !ok.contains(&p.pick) {
            p.pick = ok
                .iter()
                .copied()
                .find(|&i| i > p.pick)
                .or(ok.first().copied())
                .unwrap_or(0);
        }
        if down {
            p.pick = ok.iter().copied().find(|&i| i > p.pick).unwrap_or(p.pick);
        }
        if up {
            p.pick = ok
                .iter()
                .rev()
                .copied()
                .find(|&i| i < p.pick)
                .unwrap_or(p.pick);
        }
        let mut run = enter.then(|| found.get(p.pick).copied()).flatten();
        let named = p.pick.checked_sub(found.len()).and_then(|k| macros.get(k));
        let mut play = enter.then(|| named.map(|m| m.0.clone())).flatten();
        let mut keep = !esc;
        egui::Window::new(tr("Commands"))
            .title_bar(false)
            .collapsible(false)
            .resizable(false)
            .min_width(440.0)
            .max_width(440.0)
            .anchor(egui::Align2::CENTER_TOP, [0.0, 64.0])
            .show(ctx, |ui| {
                let field = ui.add(
                    egui::TextEdit::singleline(&mut p.query)
                        .hint_text(tr(
                            "Search commands (Ctrl+K) — Up/Down, Enter, Esc to close",
                        ))
                        .desired_width(f32::INFINITY),
                );
                field.request_focus();
                if field.changed() {
                    p.pick = 0;
                }
                ui.separator();
                if all == 0 {
                    ui.weak(tr("No command matches."));
                }
                egui::ScrollArea::vertical()
                    .max_height(320.0)
                    .show(ui, |ui| {
                        for (i, c) in found.iter().enumerate() {
                            let name = COMMANDS
                                .iter()
                                .find(|(k, ..)| k == c)
                                .map_or("", |(_, n, _)| *n);
                            let enabled = self.cmd_enabled(*c);
                            let mut button =
                                egui::Button::selectable(i == p.pick, crate::i18n::tr_path(name))
                                    .frame_when_inactive(false);
                            if let Some(k) = cmd_keys(*c) {
                                button = button.shortcut_text(k.shown());
                            }
                            let resp = ui.add_enabled(enabled, button);
                            if i == p.pick {
                                resp.scroll_to_me(None);
                            }
                            if resp.clicked() {
                                run = Some(*c);
                            }
                        }
                        for (k, (path, name)) in macros.iter().enumerate() {
                            let on = found.len() + k == p.pick;
                            let text = format!("{}: {name}", tr("Macro"));
                            let b = egui::Button::selectable(on, text).frame_when_inactive(false);
                            let resp = ui.add(b);
                            if on {
                                resp.scroll_to_me(None);
                            }
                            if resp.clicked() {
                                play = Some(path.clone());
                            }
                        }
                    });
            });
        if let Some(c) = run {
            keep = false;
            self.run_cmd(c);
        }
        if let Some(m) = play {
            keep = false;
            self.when_built(move |app| app.play_macro(&m));
        }
        if keep {
            self.palette = Some(p);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_command_is_listed_once() {
        for (i, (c, ..)) in COMMANDS.iter().enumerate() {
            assert!(
                COMMANDS[i + 1..].iter().all(|(d, ..)| d != c),
                "{c:?} listed twice"
            );
        }
        assert_eq!(COMMANDS.len(), Cmd::ToggleProps as usize + 1);
    }

    #[test]
    fn commands_are_found_by_their_words_in_english_or_turkish() {
        assert_eq!(search("export step").first(), Some(&Cmd::ExportStep));
        assert_eq!(search("glb").first(), Some(&Cmd::ExportGlb));
        assert_eq!(search("kaydet").first(), Some(&Cmd::Save));
        // dotless and dotted i, ş, ç fold alike
        assert!(search("girisim").contains(&Cmd::Interference));
        assert!(search("KÖŞE").contains(&Cmd::RoundCorner));
        assert!(search("fillet").contains(&Cmd::Fillet));
        // a word starting a name comes first: "s" finds Save before Isometric's "iso"
        assert_eq!(search("sav").first(), Some(&Cmd::Save));
        assert!(search("no such command").is_empty());
        // an empty query lists everything in menu order
        assert_eq!(search("").len(), COMMANDS.len());
        assert_eq!(search("").first(), Some(&Cmd::OpenProject));
    }

    #[test]
    fn every_command_name_has_its_turkish() {
        let keys = crate::i18n::known();
        let mut missing: Vec<&str> = Vec::new();
        for (_, path, _) in COMMANDS {
            let names = path.split("  ").next().unwrap_or("");
            missing.extend(names.split(" > ").filter(|n| !keys.contains(n)));
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }
}
