"""Страница каталога общедоступных исходных BBL/BFL записей."""
from __future__ import annotations

from html import escape
from pathlib import Path
import re

from .blackbox_library import ENTRIES, verified


def _inline(markdown: str) -> str:
    text = escape(markdown, quote=True)
    text = re.sub(r"`([^`]+)`", r"<code>\1</code>", text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", text)
    text = re.sub(r"\[([^\]]+)\]\((https?://[^ )]+)\)", r'<a href="\2">\1</a>', text)
    return text


def _render_guide(markdown: str) -> str:
    """Render the project's simple Markdown guide safely without runtime dependencies."""
    lines = markdown.splitlines()
    out, paragraph, list_tag, table = [], [], None, False

    def flush_paragraph():
        if paragraph:
            out.append("<p>" + _inline(" ".join(paragraph)) + "</p>")
            paragraph.clear()

    def close_list():
        nonlocal list_tag
        if list_tag:
            out.append(f"</{list_tag}>")
            list_tag = None

    def close_table():
        nonlocal table
        if table:
            out.append("</tbody></table></div>")
            table = False

    for line in lines:
        stripped = line.strip()
        if not stripped:
            flush_paragraph()
            close_list()
            close_table()
            continue
        if stripped.startswith("| ") and stripped.endswith(" |"):
            flush_paragraph()
            close_list()
            cells = [cell.strip() for cell in stripped.strip("|").split("|")]
            if all(set(cell) <= {"-", ":"} for cell in cells):
                continue
            if not table:
                out.append('<div class="scroll"><table><tbody>')
                table = True
            out.append("<tr>" + "".join(f"<td>{_inline(cell)}</td>" for cell in cells) + "</tr>")
            continue
        close_table()
        heading = re.match(r"^(#{1,4})\s+(.+)$", stripped)
        if heading:
            flush_paragraph()
            close_list()
            level = min(len(heading.group(1)) + 1, 5)
            out.append(f"<h{level}>{_inline(heading.group(2))}</h{level}>")
            continue
        if stripped == "---":
            flush_paragraph()
            close_list()
            out.append("<hr>")
            continue
        if stripped.startswith("> "):
            flush_paragraph()
            close_list()
            out.append(f'<blockquote>{_inline(stripped[2:])}</blockquote>')
            continue
        item = re.match(r"^(?:[-*] |\d+\. )(.*)$", stripped)
        if item:
            flush_paragraph()
            tag = "ol" if re.match(r"^\d+\. ", stripped) else "ul"
            if tag != list_tag:
                close_list()
                list_tag = tag
                out.append(f"<{tag}>")
            out.append(f"<li>{_inline(item.group(1))}</li>")
            continue
        close_list()
        paragraph.append(stripped)
    flush_paragraph()
    close_list()
    close_table()
    return "\n".join(out)


def page(root: Path, nav: str, nav_style: str, build: str) -> str:
    groups = {}
    for entry in ENTRIES:
        groups.setdefault(entry["repository"], []).append(entry)
    cards = []
    labels = {
        "pichim/bf_controller_tuning": (
            "Набор для анализа частотной характеристики и настройки линейных фильтров. "
            "Репозиторий описывает эксперименты с chirp; не считайте каждый файл chirp-опытом без проверки конкретного отчёта."),
        "aprskalo1/betaflight-blackbox-analyzer": (
            "Журналы полётов и разборы настройки, Dynamic Idle, вибраций и отказов. "
            "Часть коротких файлов может быть неполной или служебной; пустые записи исключены."),
    }
    for repo, entries in groups.items():
        rows = []
        for entry in entries:
            if not entry["size"]:
                continue
            name = escape(entry["path"])
            ready = verified(root, entry)
            bundled = bool(entry.get("bundled"))
            action = (f'<a class="download local" href="/blackbox-library/download/{entry["id"]}">'
                      f'{"Скачать из проекта" if bundled else ("Скачать снова" if ready else "Скачать BBL/BFL")}</a>')
            status = ("включён в Git · SHA-1 Git проверена" if bundled and ready else
                      "ошибка встроенного файла" if bundled else
                      "сохранён локально · SHA-1 Git проверена" if ready else "доступен по запросу")
            rows.append(f'<tr><td><code>{name}</code></td><td>{entry["size"] / 1048576:.1f} МиБ</td>'
                        f'<td>{status}</td>'
                        f'<td>{action}</td></tr>')
        cards.append(f'<section class=card><h2><a href="https://github.com/{escape(repo)}">{escape(repo)}</a></h2>'
                     f'<p>{labels[repo]}</p><p class=source>Закреплённая версия: '
                     f'<code>{groups[repo][0]["revision"][:12]}</code>. Файлы скачиваются только после нажатия; '
                     f'ничего из каталога автоматически не загружается.</p>'
                     '<div class=scroll><table><thead><tr><th>Запись</th><th>Размер</th><th>Статус</th><th></th></tr></thead><tbody>'
                     + ''.join(rows) + '</tbody></table></div></section>')
    guide_path = Path(__file__).resolve().parent.parent / "docs" / "blackbox-mentor-guide.md"
    guide_html = _render_guide(guide_path.read_text(encoding="utf-8")) if guide_path.is_file() else "<p>Методичка отсутствует в этой установке.</p>"
    return f'''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Библиотека Blackbox — bfemu</title><style>
body{{margin:0;background:#101418;color:#e6edf3;font:14px/1.55 -apple-system,Segoe UI,Roboto,sans-serif}}header{{padding:20px 24px;background:#161b22;border-bottom:1px solid #30363d}}main{{padding:18px 24px;display:grid;gap:16px}}h1{{margin:0 0 4px;font-size:20px}}h2{{font-size:16px;margin:0 0 8px}}a{{color:#58a6ff}}.sub,.source{{color:#8b949e}}.card{{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:16px}}.scroll{{overflow:auto;max-height:480px}}table{{border-collapse:collapse;width:100%;font-size:13px}}td,th{{text-align:left;padding:7px 9px;border-bottom:1px solid #30363d;vertical-align:top}}code{{overflow-wrap:anywhere;color:#7ee787}}.download{{display:inline-block;white-space:nowrap;border:1px solid #30363d;border-radius:7px;padding:4px 9px;text-decoration:none}}.note{{border-left:3px solid #d29922;padding:8px 12px;background:#1c1a14}}ol li{{margin:7px 0}}.tabs{{display:flex;gap:8px;flex-wrap:wrap}}.tab{{background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:8px;padding:9px 15px;font:inherit;cursor:pointer}}.tab[aria-selected=true]{{background:#1f6feb;border-color:#1f6feb}}.guide h2{{margin-top:22px}}.guide h3{{margin-top:18px;color:#c9d1d9}}.guide li{{margin:7px 0}}.guide blockquote{{margin:12px 0;padding:10px 14px;border-left:3px solid #58a6ff;background:#0d1117}}.guide hr{{border:0;border-top:1px solid #30363d;margin:24px 0}}.guide table{{margin:10px 0 20px}}.guide strong{{color:#f0f6fc}}.guide p{{max-width:1000px}}__NAV_STYLE__
</style>__NAV__<header><h1>Библиотека реальных Blackbox-записей</h1><div class=sub>Файлы из двух выбранных репозиториев. Всего {len(ENTRIES)} записей в каталоге, {sum(e['size'] for e in ENTRIES if e['size']) / 1e6:.1f} МБ. Загрузка по одной записи, исходные файлы не помещаются в Git и не меняют MSP-флеш.</div></header><main>
<div class=tabs role=tablist aria-label="Раздел библиотеки"><button class=tab id=tab-button-library role=tab aria-selected=true aria-controls=library-panel>Библиотека записей</button><button class=tab id=tab-button-guide role=tab aria-selected=false aria-controls=guide-panel tabindex=-1>Методичка</button></div>
<div id=library-panel role=tabpanel aria-labelledby=tab-button-library>
<div class="card note"><b>Как использовать:</b> скачайте BBL/BFL, откройте его в <a href="https://blackbox.betaflight.com/">Betaflight Blackbox Explorer</a>, изучите вкладки Setup, Gyro / PID / Motors и при необходимости экспортируйте CSV. Запись — прошлый полёт: изменение настроек в Configurator не пересчитывает её и не моделирует новый полёт.</div>
<section class=card><h2>План учебного разбора</h2><ol><li>Зафиксируйте источник и имя записи; в Explorer проверьте версию Betaflight, длительность, частоту, интервалы времени и предупреждения декодера.</li><li>Составьте перечень реально имеющихся полей. Для спектра gyro проверьте, записаны ли сырой/нефильтрованный и фильтрованный гироскоп; не подменяйте отсутствующие RPM оборотами мотора.</li><li>В Frequency-vs-RPM heatmap горизонтальная ось — RPM в Hz, вертикальная — частота спектральной компоненты; красные дорожки показывают относительную FFT-выраженность. Отдельно сравните обычные Frequency/PSD графики и укажите масштаб анализа.</li><li>Сопоставьте диагональные дорожки с RPM и газом, а почти постоянные по частоте — с возможными стационарными составляющими. Отделяйте наблюдаемую связь от гипотезы о причине.</li><li>Сформулируйте гипотезу о фильтре и ограничения вывода. Нельзя задним числом применить новый notch к записанному полёту или доказать эффект настройки на одной записи.</li></ol><p>Полная последовательная практика, вопросы наставника и критерии готовности — во вкладке <button class=tab type=button onclick="showTab('guide')">Методичка</button>.</p><p class=source>Для корректного сравнения «до/после» нужны проверяемые записи обоих состояний и сопоставимые режимы полёта, аппаратура и участки. Из-за отличий между полётами это не автоматически контролируемый эксперимент.</p></section>
{''.join(cards)}
<section class=card><h2>Происхождение и права</h2><p>Каталог фиксирует ссылки на конкретные GitHub blobs и проверяет Git SHA-1 при загрузке. Репозитории: <a href="https://github.com/pichim/bf_controller_tuning">pichim/bf_controller_tuning</a> (GPL-3.0 для проекта) и <a href="https://github.com/aprskalo1/betaflight-blackbox-analyzer">aprskalo1/betaflight-blackbox-analyzer</a> (явная лицензия репозитория не указана). Лицензия исходного кода сама по себе не устанавливает права на пользовательские журналы полётов. Каталог предназначен для личного учебного доступа: перед публичной перепубликацией записей запросите разрешение правообладателя.</p></section></div>
<section class="card guide" id=guide-panel role=tabpanel aria-labelledby=tab-button-guide hidden>{guide_html}</section>
</main><script>
function showTab(name){{const guide=name==='guide';document.getElementById('library-panel').hidden=guide;document.getElementById('guide-panel').hidden=!guide;document.getElementById('tab-button-library').setAttribute('aria-selected',String(!guide));document.getElementById('tab-button-guide').setAttribute('aria-selected',String(guide));document.getElementById('tab-button-library').tabIndex=guide?-1:0;document.getElementById('tab-button-guide').tabIndex=guide?0:-1;history.replaceState(null,'',guide?'#method':'#library')}}document.getElementById('tab-button-library').onclick=()=>showTab('library');document.getElementById('tab-button-guide').onclick=()=>showTab('guide');if(location.hash==='#method')showTab('guide');
</script></html>'''.replace("__NAV_STYLE__", nav_style).replace("__NAV__", nav)
