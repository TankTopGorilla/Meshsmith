# Devam Eden İşler (`02-devam-eden-isler/`)

Bu klasör, Meshsmith deposunda **şu an aktif olarak üzerinde çalışılan** görevlerin canlı takip alanıdır. Amaç, yarım kalmış geliştirme başlıklarını tek bakışta görünür tutmak; tamamlanan veya iptal edilen kayıtları ise burada biriktirmeden temiz bir çalışma alanı sağlamaktır.

---

## Yaşam Döngüsü Kuralları

1. **Yeni İş Açma**
   - Yeni bir geliştirme, hata giderme veya altyapı çalışması başladığında bu klasörde **ASCII-uyumlu `kebab-case`** bir Markdown dosyası açılır (örnek: `linux-fbx-paketleme.md`, `freeform-delik-koruma.md`).
   - Dosya adlarında Türkçe karakter (`ç, ğ, ı, ö, ş, ü`), boşluk veya büyük harf kullanılmaz.
   - Her dosya tek bir odaklı işi temsil eder; gereksiz alt klasör açılmaz.

2. **İş Tamamlandığında**
   - Çalışma bittiğinde sonuçlar, doğrulanan çıktılar ve değişen bileşenler özetlenerek `../01-tamamlanan-adimlar/` klasörüne taşınır veya ilgili faz belgesine eklenir.
   - Aktif iş dosyası bu klasörden **kaldırılır**.

3. **Kesin İptal Kuralı**
   - Vazgeçilen veya iptal edilen işler burada, `../01-tamamlanan-adimlar/` altında ya da başka bir arşiv klasöründe **saklanmaz**.
   - İptal kararı verildiğinde ilgili `.md` dosyası **bu klasörden derhal silinir**.

---

## Aktif İş Kartı Şablonu

Yeni bir görev açarken aşağıdaki kısa şablon kopyalanarak `kisa-is-adi.md` biçiminde doldurulur:

```markdown
# <İş Başlığı>

- **Başlangıç Tarihi:** YYYY-MM-DD
- **Durum:** Devam Ediyor

## Amaç
Bu çalışmanın çözdüğü problem ve hedeflenen sonuç (1–3 cümle).

## Kapsam / Dosyalar
- `src/...`
- `tests/...`
- İlgili betik, belge veya test kapsamı

## İlerleme Notları
- **YYYY-MM-DD:** Yapılan adım, gözlenen bulgu veya bekleyen karar.

## Tamamlanma Kriteri
- [ ] Hedeflenen davranış / çıktı gerçek veriyle doğrulandı.
- [ ] İlgili testler (`dotnet test`) sorunsuz geçti.
- [ ] Özet `../01-tamamlanan-adimlar/` altına aktarıldı ve bu dosya kaldırıldı.
```

---

## Güncel Durum (2026-12-27)

- Bu klasörde şu an **devam eden aktif bir geliştirme kaydı bulunmamaktadır**.
- Tamamlanan güncel adımlar [`../01-tamamlanan-adimlar/faz-07-calisma-notlari-klasorunun-kurulumu.md`](../01-tamamlanan-adimlar/faz-07-calisma-notlari-klasorunun-kurulumu.md) ve [`../01-tamamlanan-adimlar/faz-08-sapma-isi-haritasi-zebra-ve-metroloji-hatti.md`](../01-tamamlanan-adimlar/faz-08-sapma-isi-haritasi-zebra-ve-metroloji-hatti.md) kayıtlarına aktarılmıştır.
