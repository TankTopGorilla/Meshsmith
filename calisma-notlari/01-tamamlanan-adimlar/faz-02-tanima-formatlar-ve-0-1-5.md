# Faz 2 — Analitik Tanıma Programı (R1–R6), Çoklu Formatlar, UX ve `0.1.5` Sürümü

| Alan | Değer |
|---|---|
| **Tarih Aralığı** | `2026-11-13` – `2026-11-18` |
| **Commit Aralığı** | `2c2bb1d`..`9ec243e` (`65` commit; `v0.1.5` etiketi `9ec243e` commit'ini işaret eder) |
| **Sürüm** | `0.1.4` → `0.1.5` (`v0.1.5`) |
| **Kanıt Kaynakları** | `git log --reverse 2c2bb1d^..9ec243e`, `HANDBOOK.md` (§10.1–§10.9), `CHANGELOG.md` (`[0.1.5]`), `.hermes/plans/2026-11-13_*`, `.hermes/plans/2026-11-15_*`, `.hermes/plans/briefs/*` |

---

## Özet

Faz 2, `0.1.4` sürümünde çalışan ama gerçek parçaların önemli bölümünü 1:1 fasetli fallback'e düşüren dönüştürücüyü **ölçüme dayalı bir mühendislik programıyla** ileri taşıdı. Altı gün içinde `65` commit ile üç ana hat yürütüldü:

1. **R1–R6 Tanıma ve Geometri Programı:** Kapsama metrikleri (`coverage=`, `region_fallbacks=`), sınır yayı uç nokta düzeltmesi, dikiş merdiveni, bağlı yama bölme, `ShapeFix_Shell` korumalı eşdüzlemli birleştirme (`clamp.stl` `exit 0` kurtarma), **torus ve küre** primitifleri, ikinci şans bölütleme, `geometry3Sharp` sınırlı desimasyon (386k üçgenli `knob.stl` artık dönüştürülebilir) ve sentetiklerde kabul kriterini geçen opt-in `--segmenter ransac` motoru.
2. **P10a Çoklu Format ve P6 Masaüstü UX:** Birleşik `IMeshReader` kayıt defteriyle `.glb`, `.gltf` (`SharpGLTF`) ve `.fbx` (`AssimpNet`) içe aktarımı; aşama süresine dayalı ETA tahmincisi, STL okuma içi iptal, 2 MB günlük döndürme, tek tıkla tanı kopyalama ve `System.Net` yasağını kanıtlayan `NoNetworkTests`.
3. **Ölçülerek Geri Alınan veya Reddedilen Deneyler (R5, E1, E1-T5, R6b):** Paylaşımlı topoloji kabuğu (`R5`), analitik-fasetli dikiş teli (`E1`), analitik dikiş ön-kontrolü (`E1-T5`) ve `knob.stl` üzerinde RANSAC varsayılanlaştırması (`R6b`) yalnızca hipotez değil tam boru hattı ölçümleriyle sınandı; net fayda vermeyen veya sapmayı büyüten yaklaşımlar geri alınarak hem kod tabanı temiz tutuldu hem de gelecekteki Freeform NURBS kararının veriye dayalı temeli oluşturuldu.

---

## 1. R1 / R1.2 / R1.3 — Kapsama Metrikleri, Sınır Yayı, Gövde Bazlı Bozulma ve `clamp.stl` Kurtarma (`2026-11-13`–`2026-11-14`, `2c2bb1d`..`a135bf9`)

Faz 2'nin başlangıç ölçümleri (`2026-11-13_204329-recognition-program-skeleton.md`) çarpıcı bir gerçeği ortaya çıkardı: 6 korpus parçasının 4'ünde sınıflandırıcı zaten üçgenlerin **%94.2–%99.2**'sini analitik olarak tanıyordu (`Part 1` %94.2, `Part 2` %96.8, `IKI KATLI MONT` %99.2). Sonucu faset yığınına çeviren şey tanıma değil, yüz budama hataları ve tek bir gövde dikilemediğinde tüm parçayı sıfırlayan genel fallback idi.

### 1.1 R1 — Metrikler, Uç Nokta Yayı Düzeltmesi ve Dikiş Merdiveni (`2c2bb1d`..`4764108`)
- `2c2bb1d`: README'ye gerçek `pin.stl` dönüşüm ekran görüntüsü (`docs/images/meshsmith-pin.png`) eklendi.
- `5618ac2`: `Pipeline/RecognitionStats.cs` eklendi; CLI, `report.json` ve `faces.json` içine `coverage=` ve `region_fallbacks=` metrikleri taşındı.
- `5faea77` (RED) & `066ee55` (FIX): `clamp.stl` üzerinde 7 bölgenin düşmesine yol açan `BRepBuilderAPI_PointProjectionFailed` hatasının gerçek nedeni prob ile bulundu: sorun >π yaylar değil, Kasa ile sığdırılan 2D çemberin köşe uç noktalarını `1e-7` projeksiyon toleransıyla kaçırmasıydı. `CurveFitter2d` çember merkezini uç noktaların orta dikmesine kaydıracak şekilde düzeltildi; `clamp.stl` üzerindeki `region_fallbacks` sayısı **7 → 0** oldu (`FaceBuilderArcTests`).
- `341279c` & `4764108`: `SolidBuilder.SewRobust` dikiş merdiveni (`1×`, `2×`, `4×`, `8×` tolerans artırımı) eklendi ve `FreeEdges == 0` olduğu halde geçersiz kalan kabuklarda tolerans artırmanın işe yaramadığı ölçülerek erken çıkış koruması konuldu (`SewLadderTests`).
- `bed04a0` & `8e5d9f6`: Genel fallback yerine `Pipeline/RegionComponents.cs` ile ilk gövde bazlı bozulma (per-body degradation) kuruldu (`Core 54 → 62 / App 140`).

### 1.2 R1.2 — Bağlı Yama Bölme ve Gövde Bazlı Düşüşün Devreye Girmesi (`f26fde1`..`b088628`)
R1 sonrası yapılan korpus kontrolünde tüm 6 korpus satırının `0.1.4` ile bayt-özdeş kaldığı görüldü. Ölçülen kök neden iki katmanlıydı: `PrimitiveClassifier` tüm tanınmayan üçgenleri tek bir `FacetedPrimitive` bölgesinde topluyor, daha da önemlisi `MergeSameSurface` eşdüzlemli düzlemleri gövdeler **arasında** komşuluk kontrolü olmadan birleştirerek `RegionComponents.Group` çıktısını tek bileşene indiriyordu.
- `f26fde1` (RED), `47ab423`, `1f316df`: Önce artık bölge, ardından `PrimitiveClassifier.Classify` çıkışındaki **her bölge** kenar bağlantılılığına göre yamalara bölündü; böylece hiçbir bölge iki ayrı gövdeye köprü kuramaz hale geldi (`PrimitiveClassifierSplitTests`).
- `b4c4061` & `b088628`: Gövde bazında yeniden kurulan ancak `BRepCheck` itirazı alan kapalı kabukların korunması (son kararı doğrulanan dosyanın vermesi) sağlandı.
- **Ölçülen Korpus Etkisi (`Core 62 → 66 / App 140`):**
  - `IKI KATLI MONT P1` ve `Part 2` (aynı 2,784 üçgenli mesh): **2,784 → 2,024 yüz** (8 katı, %96.8 kapsama, `prismatic`, `valid=True`).
  - `IKI KATLI MONT`: **7,787 → 7,266 yüz** (10 katı).
  - `ATLAS`: **978 → 935 yüz** (7 katı).
  - `pin.stl`: **4 yüz, %100.0**, değişmeden korundu.

### 1.3 R1.3 — `clamp.stl` Kurtarma ve `MergeOrKeepExact` (`2026-11-14`, `c7112fd`..`a135bf9`)
`clamp.stl` dosyasının `exit 5` ile başarısız kalmasının nedeni incelendiğinde, suçlunun ne kaynak mesh ne de tanıma olduğu kanıtlandı (`HANDBOOK.md` §10.2):
- `c7112fd`: `fixtures/clamp_body0.stl` eklendi ve RED test (`SolidBuilderUnifyRepairTests`) ile 5,076 fasetli body 0 kabuğunun ham halde `BRepCheck`-temiz (`free=0`, geçerli katı) olduğu kanıtlandı.
- Kök neden: `SolidBuilder.Sew` içindeki `ShapeUpgrade_UnifySameDomain` çağrısı disk yapısında olmayan eşdüzlemli çene bölgesini tek `Geom_BezierSurface` yüzüne birleştirirken kendi kendini kesen tel (`SelfIntersectingWire`, `UnorientableShape`, `BadOrientationOfSubshape`) oluşturuyor ve kod bu şekli doğrulamadan döndürüyordu.
- `88e6f3f` & `a135bf9`: `SolidBuilder` içine `MergeOrKeepExact` eklendi — birleştirme sonucu doğrulanır; geçersizse kabuk başına `ShapeFix_Shell(FixFaceMode=1, FixOrientationMode=1)` ile onarım denenir, o da başarısız olursa tam fasetli kabuk korunur.
- **Sonuç (`Core 66 → 69 / App 140`):** `clamp.stl` **`exit 0`, `faces=4444`, `solids=4`, `valid=True`, `artifact=verified`** sonucuna geçti. Korpustaki `IKI P1` body 2'nin ise birleştirme değil gerçek bir mesh kusuru (yönlendirilemeyen `1.1e-7 mm²` kıymık üçgenler) olduğu belgelenerek sınır çizildi.

---

## 2. R3 — Torus ve Küre Primitifleri (`2026-11-14`, `b108e40`..`72b1188`)

`clamp.stl` çenesindeki kavisli bölgeleri ve dönel yüzeyleri kapsayabilmek için primitif ailesi düzlem/silindir/koniden **torus ve küreye** genişletildi (`Core 69 → 91 / App 140`):

- `b108e40`: `Fit/Primitive.cs` içine `TorusPrimitive` (işaretli tüp mesafesi, eksen üzerinde kararlı normal) ve `SpherePrimitive` eklendi (`TorusSpherePrimitiveTests`).
- `f0ce1f0`: `Brep/UvProjector.cs` hem `U` hem `V` yönünde açma (unwrap) yapacak ve yapay periyot uydurmayı bırakacak şekilde düzeltildi; bu düzeltme silindir yamalarının `12×` büyük çıkması hatasını giderdi (`UvProjectorPeriodicTests`).
- `16201a7` & `0972006`: `Fit/Fitters.cs` ve `PrimitiveClassifier.cs` içine `FitTorus` (en büyük özvektör ekseni, doğrusal `d/r`, Kasa çemberi; yalnızca torus için `2×` refit) ve `FitSphere` (cebirsel sığdırma) eklendi. Sıralama kritik bulundu: küre sığdırma silindir ve koniyi kusursuz kabul ettiğinden (önce denenirse `pin.stl` kapsaması **%100 → %32.5** düşüyor) torus ve küre **koniden sonra** çalıştırıldı; küre sığdırma ayrıca eşmerkezli çemberlerin sahte küre sayılmaması için `>= 3` enlem halkası koruması ve yarıçap sınırları arkasına alındı (`TorusFitTests`, `TorusRecognitionTests`).
- `d6dd5ef`: `FacesDocument` ve `FaceMix` içine `toruses` / `spheres` sayaçları `int` varsayılanlarıyla eklenerek eski `faces.json` dosyalarıyla geriye dönük uyumluluk korundu (`FacesSummaryTorusTests`).
- `75c2395`: `SurfaceFactory` genişletildi ve kapalı torus/küre gövdeleri için `Brep/ClosedFaceBuilder.cs` yazıldı (UV kutusuyla budama, periyot başına U-yarısı bölme ve `unify=false` — çünkü çift periyodik birleşik yüz STEP yazıcıda hiçbir şey aktarmıyor; `TorusFaceTests`).
- `72b1188` **Ölçüm ve Dürüst Sınır:**
  - `64×32` sentetik iki-torus fikstürü (8,192 üçgen): **%0 → %100.0 torus kapsaması**, `faceted=0`, **`4 yüz, 2 katı, valid=True, artifact=verified`**, tam hacim `3,553.06 mm³`.
  - `clamp.stl` çenesi: Kapsama yalnızca **%33.6 → %34.3** oynadı (39 üçgen küreye gitti). Ölçüm, 3,372 üçgenlik çenenin herhangi bir eksen etrafında dönel yüzey **olmadığını** kanıtladı (2,000 aday eksende en iyi meridyen artığı `7.96 mm` vs `0.012 mm` tolerans = `666×`). Ayrıca kaba `24×12` toruslarda sagitta artığı nedeniyle sığdırmanın mümkün olmadığı kaydedildi.

---

## 3. R2 — İkinci Şans Bölütleme (`2026-11-14`, `dec3793`..`8fe0586`)

Bölütleme sonrasında fasetli artık (leftover) bölgesinde kalan küçük veya pürüzlü düzlem/eğri parçalarını kurtarmak için ikinci şans geçişi tasarlandı (`Core 91 → 99 / App 140`):

- `dec3793`: `Seg/RegionGrower.cs` içine yalnızca belirli bir üçgen alt kümesinde çalışabilen `allowed` aşırı yüklemesi eklendi (`RegionGrowerRestrictTests`).
- `f746a52`: `PrimitiveClassifier.cs` içine `SecondChance` geçişi eklendi: artık üçgenler komşu bütün bölgelerle genişletilir (`Dilate`), **20°** ile yeniden büyütülür, sığmayanlar **12° / 6° / 3°** bölme merdiveninden geçirilir. İki temel güvenlik kuralı zorunlu kılındı:
  1. **16 üçgen tabanı (`MinPieceTriangles = 16`):** Bu taban olmadan 3° bölme `clamp` çenesinde **963 tek üçgenli düzlemle %78.7 sahte kapsama** üretiyordu.
  2. **Monoton kabul kuralı (`kept >= owned`):** Bir parça yalnızca analitik bölgelerden aldığı üçgenden en az o kadarını analitik olarak geri kazandırıyorsa kabul edilir; böylece kapsama asla düşemez. Geçiş `MergeSameSurface`/`SplitByConnectivity` öncesinde çalışır (`SecondChanceTests`).
- `8fe0586` **Ölçülen Sonuçlar ve Sınıflandırıcı–Dışa Aktarım Farkı:**
  - `ATLAS.stl`: sınıflandırıcı kapsaması **%64.746 → %79.036**.
  - `clamp.stl`: **%34.302 → %55.429**.
  - `fixtures/clamp_body0.stl` (depo içi tanık): **%33.865 → %57.939**.
  - Diğer tüm parçalar (`pin`, `P1`, `IKI`, `washer`, dört torus fikstürü) bayt-özdeş kaldı.
  - **Kritik Ayrım:** Bu kazanımlar yalnızca **sınıflandırıcı** düzeyindedir; ilgili gövdeler hâlâ dikişte kapanmadığı ve fallback yeniden fasetlediği için dışa aktarılan STEP yüz sayıları bayt-özdeş kaldı (`ATLAS` `faces=935 / faceted=3768`, `clamp` `faces=4444 / faceted=5784`).
  - **Dürüst Redler:** Eğrilik tabanlı bölütleme (curvature-aware) ek kazanç üretmediği için elendi. `knob.stl` (386,266 üçgen) zaten `369,852` üçgenlik tek bölge veriyordu; bölme merdiveni 41.2 sn içinde 5,091 düzlem bölgesiyle yalnızca sahte %40.5 "düzlem çorbası" üretiyor ve tam dönüşüm 900 sn zaman aşımına düşüyordu.

---

## 4. R4 — Yoğun Mesh'ler İçin Sınırlı Desimasyon (`2026-11-14`, `c29e38f`..`d503b98`)

386,266 üçgenli `knob.stl` gibi yoğun ağları dönüştürülebilir hale getirmek için saf yönetilen C# tabanlı sınırlı desimasyon eklendi (`Core 99 → 104 / App 140`):

- `c29e38f`: `geometry3Sharp 1.0.324` (`BSL-1.0`) kuadrik hata `Reducer` üzerine `Mesh/Decimator.cs` yazıldı; indirgeme sonrası su geçirmezlik korunur ve kaynak mesh'e göre gerçek sapma ölçülür (`DecimatorTests`).
- `c3f8879`: `ConversionOptions` ve `ConversionPipeline` içine sınıflandırma öncesinde çalışan `DecimateAbove = 200,000` → `DecimateTarget = 60,000` üçgen yolu eklendi (varsayılan kapalı; CLI bayrakları `--decimate` ve `--decimate-target`; indirgeme sonrası yeniden onarım çalışır, `DecimationOptionsTests`).
- `34e771a`: `ConversionResult`, `ConversionReport` ve `FacesDocument` içine `decimate_from_triangles` ve `decimate_deviation` alanları eklendi (`DecimationReportTests`).
- `d503b98` **Ölçüm (`knob.stl` Dönüştü, Ancak 938 sn Dikiş Duvarı Ortaya Çıktı):**
  - Daha önce 900 sn zaman aşımına düşen `knob.stl` (**386,266 üçgen**): **`exit 0`, `valid=True`, `artifact=verified`, 1 katı, `faces=59,849`, hacim `9,575.456 mm³`**, desimasyon süresi **`1.08 sn`**, sapma **`0.228× tol`** (`decim=`).
  - 200,000 üçgen altındaki tüm korpus parçaları, `clamp`, `pin` ve torus fikstürleri bayt-özdeş kaldı.
  - **Aşılamayan 10 Dakika Hedefi ve Gerçek Darboğaz:** Toplam süre **`1,159.83 sn` (19.3 dk)** ölçüldü: `reading=0.96s`, `recognising=20.90s`, `building=3.66s`, **`sewing=938.33s`**, `writing=22.89s`, `verifying=128.36s`, `validating=44.73s`. Maliyet desimasyondan değil, 2,010 serbest kenarla düşen analitik dikişin ardından 60,000 faseti yeniden diken fallback'ten geliyordu. Üstelik `coverage=%4.5` idi — yani `knob.stl` artık **dönüştürülebilir**, ama henüz **düzenlenebilir** değildi.

---

## 5. P10a Çoklu Format İçe Aktarımı ve P6 Masaüstü UX / Güvenilirlik (`2026-11-14`–`2026-11-15`)

### 5.1 P10a — Birleşik `IMeshReader` Kayıt Defteri, glTF/GLB ve FBX (`91351fe`..`e726996`, `e1a31a6`, `1719a97`)
Blender ve web ekosisteminden doğrudan dosya açabilmek için STL sabit çağrısı kaldırıldı ve format kayıt defteri kuruldu:
- `91351fe` & `01205b5`: `Import/IMeshReader.cs`, `Import/MeshReaders.cs` ve mevcut `StlReader`'ı davranışını değiştirmeden sarmalayan `Import/StlMeshReader.cs` eklendi. `IMeshReader` ilk günden `CancellationToken` ve bayt ilerleme geri çağrısı taşıyacak biçimde tasarlandı. Kayıt defteri önce uzantıya bakar, yalnızca eşleşme yoksa 512 bayt başlık okur (aksi halde named pipe akışında seek yapılamadığı için iki App iptal testi kırılıyordu). 4 STL fikstürünün maskeli SHA-256 değerleri (`cube_10` `10ce4285`, `cylinder` `f0505066`, `cone` `c1afd402`, `washer` `237934bf`) bayt-özdeş korundu (`ReaderRegistryTests`, `PipelineImportTests`).
- `c05a807` (**glTF / GLB**): `SharpGLTF.Core 1.0.7` ile `Import/GltfMeshReader.cs` eklendi (`TRIANGLES`, `TRIANGLE_STRIP`, `TRIANGLE_FAN`, indekssiz mesh'ler, iç içe düğüm dünya dönüşümleri ve örneklemeler). glTF spesifikasyonu metre olduğundan `0.01` birimlik `fixtures/import/cube_metres.glb` tam **`10 mm` / `1,000.000 mm³`** olarak açılır ve raporda `units="glTF · metres · ×1000"` yazar. Draco sıkıştırmalı (`KHR_draco_mesh_compression`) veya nokta/çizgi sahneleri yığın izi yerine açık hata mesajıyla `exit 1` verir (`GltfReaderTests`).
- `e726996` (**FBX**): Problar `FbxSharp`'ın Blender binary FBX 7.4 dosyalarını 5 denemede de okuyamadığını gösterdiğinden `AssimpNet 4.1.0` (`Import/FbxMeshReader.cs` + `NativeLoader.cs` güncellemeleri) seçildi. Blender tüm birim ayarlarında `UnitScaleFactor=1.0` yazdığı için sessiz tahmin yerine her FBX okumasında açık birim uyarısı üretilir (`TreatNumbersAsMillimetres` `bool?` yapılarak glTF varsayılanı metre, FBX varsayılanı mm oldu; `FbxReaderTests`).
- `e1a31a6` & `1719a97`: WPF katmanındaki `FileDialogService`, prob ve `MeshPreview` kayıt defterine bağlandı; kullanıcı artık dosya açma penceresinden `.stl`, `.glb`, `.gltf` ve `.fbx` dosyalarının tamamını açıp önizleyebilir (`MeshReaderWiringTests`, `App 155 → 159`).

### 5.2 P6 — Aşama Ağırlıklı ETA, Okuma İçi İptal, Günlük Döndürme ve Çevrimdışı Kanıt (`fa8e890`..`d902061`)
- `fa8e890` & `aaf8240`: `Services/EtaEstimator.cs` ile durum çubuğuna kalan süre tahmini eklendi (`EtaEstimatorTests`, `StatusBarEtaTests`). Basit yüzde hesabı Part 1'de `3.0×`, `knob.stl`'de `133×` yanıldığı için tahminci ölçülmüş aşama ağırlıklarına, son 3 örnekle yumuşatmaya ve fasetli fallback için tek bir etiketli yeniden temel almaya dayandırıldı.
- `f792273` & `817b47d`: `StlReader` ve `StlMeshReader` içine her `4,096` üçgende (~`0.16 ms` ayrıştırma aralığı) `CancellationToken` denetimi ve bayt ilerlemesi eklendi; okuma aşamasında iptal edildiğinde uygulamanın hazır duruma döndüğü, çalışma dizini bırakmadığı ve işçinin `exit 3` ile kapandığı testle doğrulandı (`StlMeshReaderCancellationTests`, `WorkerConversionTests`).
- `bccf8e9`: `Services/LogFile.cs` ile 2 MB sınırında günlüğü silmek yerine `meshsmith-app.1.log` olarak döndürme getirildi; `DiagnosticBundle` her iki günlük dosyasını da taşır (`LogFileTests`).
- `c736744`: `Services/IClipboard.cs` ve `SourcePanel.xaml` güncellemesiyle sürüm, hata metni ve tanı paketi yolunu dosya iletişim kutusu açmadan tek tıkla panoya kopyalayan `Copy diagnostics` komutu eklendi.
- `6cd4aed`: `tests/Meshsmith.App.Tests/NoNetworkTests.cs` eklendi; derlenen ürün assembly'lerinin meta verilerini inceleyerek hiçbirinde `System.Net` referansı bulunmadığını derleme zamanında kanıtlar.
- `895853a` & `d902061`: P6 ve P10a sözleşmeleri README'ye işlendi; `tools/corpus-run.py` Türkçe dosya adlarında CLI çıktısını çözerken patlamayacak şekilde esnek kod çözmeye alındı (`Core 130 / App 155`).

---

## 6. R5 ve E1 Deneyleri — Ölçülerek Geri Alınan Girişimler (`2026-11-15`)

Faz 2'nin en öğretici bölümü, kağıt üzerinde son derece mantıklı görünen üç performans/kalite hipotezinin gerçek verilerle ölçülüp net fayda üretmediği için disiplinli biçimde **geri alınması (revert)** oldu.

### 6.1 R5 — Paylaşımlı Topoloji Kabuğu (`c3c95a6`..`07250a6`, geri alım `5b907b2`..`53649bd`)
- **Hipotez:** 60,000 üçgenlik fasetli fallback'in `938 sn` sürmesinin nedeni her üçgeni ayrı `TopoDS_Face` yapıp `BRepBuilderAPI_Sewing` ile komşuluk aratmaktır; mesh'in kendi paylaşımlı köşe ve kenar topolojisinden doğrudan kabuk kurulursa (`FacetedShellBuilder`) dikiş süresi çöker.
- **Uygulama ve Ölçüm:** `c3c95a6`, `ebd118b`, `a5ca006` (`clamp`'in 4 gövdesi köşe temasından tek gövde sanılıp `5784/1` gerilemesi verince kenar komşuluğunda tek gövde zorunluluğu eklendi) ve `07250a6` ile sistem kuruldu (`Core 130 → 137`). Yalıtılmış probda paylaşımlı kabuk gerçekten **`12.157 sn`** + unify `2.862 sn` ile aynı `59,849` yüzü ve `9,575.456 mm³` hacmi üretti.
- **Neden Geri Alındı?** Uçtan uca `knob.stl` kapı koşusunda kimsenin beklemediği **`verifying` (STEP geri okuma)** aşaması patladı:
  - `verifying`: `118.57 sn` → **`1,091–1,250 sn` (9–10× yavaşlama)**; STEP varlık sayısı `2,425,838` → `2,515,496`.
  - `sewing`: `1,015.76 sn` → `868.79 / 997.28 sn` (beklenen 322 sn yerine yalnızca 18–147 sn kazanç; çünkü boru hattındaki fasetli dikiş zaten tek basamakta `66.5 sn`'de kapanıyor, kalan yük analitik dikiş merdivenindeydi).
  - **Toplam süre:** `1,227.22 sn` → **`2,058–2,340 sn`** (neredeyse `2×` daha yavaş!).
- **Karar:** `5b907b2`, `942ac17` ve `53649bd` ile üç commit de geri alındı; kod tabanı `d902061` ile bayt-özdeş hale getirildi (`HANDBOOK.md` §10.6).

### 6.2 E1 — Analitik–Fasetli Dikiş Hattı (Export Seam) Deneyi (`6750122`, geri alım `ddf0eb7`)
- **Teşhis:** `ATLAS.stl` (bileşen 4) üzerinde beş hipotez tek tek ölçüldü (`HANDBOOK.md` §10.7). Baskın mekanizma yapısal çıktı (**H3 doğrulandı**): bileşen 4'teki 13 serbest kenarın 8'i analitik–fasetli sınırdaydı (`42` analitik–fasetli mesh kenarına karşılık per-body dikiş listesinde `0` faset yüzü bulunuyordu). Tolerans büyütme (`2e-3` → `4.096 mm`: 13→8→13 serbest kenar, asla 0 değil — H4 çürütüldü) ve `ShapeFix_Shell(1,1)` (13 → 14 serbest kenar — H5 çürütüldü) işe yaramadı.
- **Uygulama ve Ölçüm (`6750122`, `Core +6`):** `Brep/SeamBoundary.cs` ve `FaceBuilder` dikiş teli eklendi (sınırın mesh köşelerinden düz segmentlerle kurulması). Ancak parça ölçeğinde `ATLAS` dikiş yüzlerinin **%54'ü (34/63)** `BRepCheck` tarafından reddedildi (%10 bütçesinin çok üstünde): OCCT `1e-6` kopuk köşede `DisconnectedWire` veriyor, pcurve projeksiyonu `1e-7` istiyor, oysa ATLAS köşeleri sığdırılmış yüzeyden `1.6e-3`'e kadar uzaktaydı ve eğri yüzeyde kiriş yüzünün alanı `0` çıkıyordu.
- Tüm yüzleri gövde bazında birlikte dikme testi (T3) `ATLAS`'ta olumlu sonuç verirken (`faces 935→922`, `faceted 3768→3346`, `15.44→8.88 sn`), `clamp`'te hacmi **`+0.486 mm³`** kaydırdı (`5788.608 → 5788.122`) ve dikişi `%32` yavaşlattı (`26.62 → 35.15 sn`).
- **Karar:** Kamu dalında ölü kod bırakmamak için `ddf0eb7` ile geri alındı; bulgular `HANDBOOK.md` §10.7 ve `e1-export-seam-subplan.md` içine kaydedildi.

### 6.3 E1-T5 — Analitik Dikiş Ön-Kontrolü Deneyi (`003cecc`, `cfed7ab`, geri alım `30c4cbe`, `aee3ea4`)
`0.1.5` sürüm güncellemesinin hemen ardından (`2026-11-15`), birbirine bitişik tek bir analitik–analitik kenarı bile olmayan bileşenlerde (`Pipeline/AnalyticSeam.cs`, `AnalyticSeam.CanClose`, `skipped_ladders`) kapanması imkânsız per-body dikiş merdivenini atlama deneyi (`003cecc`, `cfed7ab`) uygulandı. Aynı gün `30c4cbe` ve `aee3ea4` ile her iki commit de geri alınarak R5/E1'in "kanıtlanmış net uçtan uca kazanç üretmeyen kodu ana dalda bırakmama" ilkesi korundu.

---

## 7. `0.1.5` Sürümü (`2026-11-15` / `2026-11-18`, `4922692`, `f42a19e`, Etiket `v0.1.5`)

- `4922692` (`2026-11-15`): `Meshsmith.App.csproj` (`0.1.5`), `app.manifest` (`0.1.5.0`) ve sürüm metnini doğrulayan `MainViewModelDiagnosticsTests.cs` güncellendi.
- `f42a19e` (`2026-11-15`): `README.md` yeni içe aktarım formatları (`.stl`, `.glb`, `.gltf`, `.fbx`), birim sözleşmesi ve R1–R4 / P6 / P10a sonuçlarıyla güncellendi (bu commit anında **Core 130 / App 159** test).
- **Etiket ve Test Sayısı Notu:** `v0.1.5` git etiketi (`b4b19cf`), R6a/R6b çalışmalarının tamamlanmasının ardından `2026-11-18` tarihli `9ec243e` commit'ine yerleştirildi. `9ec243e` üzerindeki `README.md`, `HANDBOOK.md` §10.8 ve test kaynakları **Core 150 / App 159** (`tests/Meshsmith.Core.Tests` içinde `150` `[Fact]`) değerini doğrulamaktadır; `0.1.6` sırasında geriye dönük oluşturulan `CHANGELOG.md` `[0.1.5] - 2026-11-18` girişinde ise test toplamı **Core 154 / App 159** olarak özetlenmiştir.

---

## 8. R6a ve R6b — RANSAC Hipotez Segmenteri ve Ölçüme Dayalı Ret (`2026-11-17`–`2026-11-18`, `fd06bfd`..`9ec243e`)

R2 ve R4 ölçümleri, `knob.stl`'nin 369,852 üçgenlik kubbe/tırtıl bölgesinin dihedral bölge büyütmeyle çözülemediğini göstermişti. Bunun üzerine ardışık hipotez-ve-doğrulama (RANSAC) segmenteri geliştirilip önce sentetiklerde (`R6a`), ardından gerçek `knob.stl` üzerinde (`R6b`) sınandı.

### 8.1 R6a — Motor, Fikstür Hatalarının Yakalanması ve `--segmenter` Bayrağı (`fd06bfd`..`26ee48d`)
- `fd06bfd` (WIP), `577aa0d`, `8766399`, `26ee48d`: `Seg/RansacSegmenter.cs`, `Seg/CentroidGrid.cs` ve CLI `--segmenter flood|ransac` bayrağı eklendi (varsayılan `flood`; geçersiz değer sessiz düşüş yerine `exit 2` verir).
- **Yakalanan 3 Fikstür ve 2 Gerçek Motor Hatası (`577aa0d`):**
  - "480 üçgen imzası"nın motor değil fikstür hatası olduğu kanıtlandı (`CylinderSide`, `Cone` ve `TwoPrimitive` yükseklik ne olursa olsun tek halka üretiyordu; `stacks` zorunlu parametre yapıldı). `R2Drum` kubbe tepesindeki 480 dejenere üçgen ve 47.7°'lik tepe açısı düzeltildi (`amplitude 0.55 → 0.10`, maks 11.31°); torus negatif testi tam kapalı torus yerine açık `TorusPatch` ile değiştirildi.
  - **Gerçek Motor Hatası 1:** 16 üçgen tabanı kabul edilen *küme* yerine her **bağlantılı bileşene** ayrı uygulandı; böylece silindir üzerindeki 8 üçgenli 2,000 küçük yamanın sahte silindir yüzü olarak kabul edilmesi engellendi (`2,000 → 0` bölge).
  - **Gerçek Motor Hatası 2:** Taban altı bileşenler hipotez üretmeden önce budandı; test süresi **`420 sn → 95 sn`** indi.
- **Sentetik Kabul Kriteri (K1–K8 — TAMAMI GEÇİLDİ, `Core 130 → 150 / App 159`):**
  - Düzlem / silindir / küre / koni tekil kurtarma: her biri **%100.0** (`5,000` / `9,600` / `26,600` / `19,200` üçgen).
  - Tam torus: **%100.0** (`R=19.9980`, `r=6.9996`, hedef `20`/`7`).
  - İki-primitifli ayrım: **%100.0**, tam `2` bölge (`14,792` düzlem + `24,000` silindir).
  - Eşleştirilmiş R2 davulu (31,920 üçgen): **RANSAC %97.5** vs **flood %19.5** (gerçek CLI 8,576 üçgen davulda `%95.0` vs `%20.9`).
  - Atama doğruluğu **7/7** (0 tekrar, 0 eksik); `tr-TR` dahil deterministik; `60,000` üçgen performansı **`0.27 sn`** (2,500 bölge); G3 gerileme yok (`flood` ile `faces.json` bayt-özdeş, STEP maskeli özdeş).

### 8.2 R6b — Gerçek `knob.stl` Ölçümü ve Net Ret Kararı (`2026-11-18`, `9ec243e`)
Aynı derleme ve aynı parametrelerle gerçek `knob.stl` üzerinde `flood` (varsayılan) ile `ransac` karşılaştırıldı (`HANDBOOK.md` §10.9):

| Metrik | `flood` (varsayılan) | `ransac` (`--segmenter ransac`) | Fark |
|---|---:|---:|---|
| Kapsama (`coverage`) | %4.5 | %6.6 | +2.1 puan |
| Tanıma (`recognising`) | 20.90 sn | 204.97 sn | **9.8× yavaş** |
| Dikiş (`sewing`) | 938.33 sn | 1,216.19 sn | +277.86 sn |
| Toplam süre (`total`) | 1,159.83 sn | 1,929.14 sn | **+%66** |
| **Sapma (`deviation`)** | **`0.005794 mm`** | **`0.084987 mm`** | **14.7× daha kötü** |
| Yüzler / Geçerlilik | 59,849 · valid · verified | 59,849 · valid · verified | farklı maskeli STEP hash (`963bde5d…` vs `e2a4b746…`) |

**Karar (`9ec243e`):** **R6b reddedildi.** Yalnızca +2.1 puan kapsama uğruna **14.7× doğruluk kaybı** ve **+%66 süre artışı** net bir gerilemedir; RANSAC çok daha gevşek artıkla yüzey kabul ettiği için kaynak mesh'i daha kötü temsil eden bir katı üretmiştir. Varsayılan segmenter `flood` olarak bırakıldı; sentetiklerde kanıtlı ve sıfır maliyetli motor ise `--segmenter ransac` bayrağının arkasında tutuldu.

---

## Kazanımlar ve Çıkarılan Dersler

- **Tek aşamadaki hızlanma uçtan uca kazanım demek değildir (R5 dersi):** `FacetedShellBuilder` kurulumu `12.2 sn`'ye indirse de STEP geri okuma (`verifying`) maliyetini `9–10×` şişirerek toplam süreyi neredeyse ikiye katladı. Her optimizasyon tüm boru hattı ve `verifying` aşaması dahil ölçülerek kabul edilmelidir.
- **Sınıflandırıcı kapsaması ≠ düzenlenebilir çıktı (R2 & R6 dersi):** `ATLAS` (%79.0) ve `clamp` (%55.4) yüksek sınıflandırıcı kapsamasına ulaşsa da dikiş başarısız olduğunda dışa aktarılan STEP hâlâ fasetli kalır. Ayrıca parça boyutu tabanı (`MinPieceTriangles = 16`) her bağlantılı bileşene uygulanmadığında kapsama yüzdesi kolayca oyunlaştırılabilir (963 tek üçgenli düzlem veya 2,000 adet 8 üçgenli silindir yaması).
- **Ölçümle çürütülen kodu ana dalda bırakmamak:** R5, E1 ve E1-T5 geri alımları, varsayımla değil gerçek veriyle karar verme kültürünü ve kamu dalında ölü/zararlı kod biriktirmeme disiplinini yerleştirdi.
- **Sığdırma sırası ve geometrik bekçiler hayati önemdedir (R3 dersi):** Küre sığdırma silindir/koniyi yuttuğu için koniden sonra çalışmalı ve enlem halkası bekçisi taşımalı; çift periyodik kapalı yüzeyler STEP yazıcı hatası nedeniyle `UnifySameDomain` dışında bırakılmalıdır.
- **Birimler sessizce tahmin edilmemelidir (P10a dersi):** glTF spesifikasyon gereği metre (`×1000`) dönüştürülürken, Blender FBX dosyalarının güvenilir birim bilgisi taşımadığı kanıtlandığından sessiz tahmin yerine açık uyarı sözleşmesi benimsendi.
- **Organik/tırtıklı yoğun yüzeyler segmenter değil, farklı bir mimari ister (R6b dersi):** `knob.stl` üzerindeki %95'lik fasetli kütle daha iyi bir analitik segmenterle çözülemez; bu dürüst tespit, ileride `0.2.0` sürümünde inşa edilecek Freeform NURBS boru hattının gerçek gerekçesini oluşturdu.
