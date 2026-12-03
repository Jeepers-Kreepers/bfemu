"""Страница каталога общедоступных исходных BBL/BFL записей."""
from __future__ import annotations

from html import escape
from pathlib import Path

from .blackbox_library import ENTRIES, verified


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
    return f'''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Библиотека Blackbox — bfemu</title><style>
body{{margin:0;background:#101418;color:#e6edf3;font:14px/1.55 -apple-system,Segoe UI,Roboto,sans-serif}}header{{padding:20px 24px;background:#161b22;border-bottom:1px solid #30363d}}main{{padding:18px 24px;display:grid;gap:16px}}h1{{margin:0 0 4px;font-size:20px}}h2{{font-size:16px;margin:0 0 8px}}a{{color:#58a6ff}}.sub,.source{{color:#8b949e}}.card{{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:16px}}.scroll{{overflow:auto;max-height:480px}}table{{border-collapse:collapse;width:100%;font-size:13px}}td,th{{text-align:left;padding:7px 9px;border-bottom:1px solid #30363d;vertical-align:top}}code{{overflow-wrap:anywhere;color:#7ee787}}.download{{display:inline-block;white-space:nowrap;border:1px solid #30363d;border-radius:7px;padding:4px 9px;text-decoration:none}}.note{{border-left:3px solid #d29922;padding:8px 12px;background:#1c1a14}}ol li{{margin:7px 0}}__NAV_STYLE__
</style>__NAV__<header><h1>Библиотека реальных Blackbox-записей</h1><div class=sub>Файлы из двух выбранных репозиториев. Всего {len(ENTRIES)} записей в каталоге, {sum(e['size'] for e in ENTRIES if e['size']) / 1e6:.1f} МБ. Загрузка по одной записи, исходные файлы не помещаются в Git и не меняют MSP-флеш.</div></header><main>
<div class="card note"><b>Как использовать:</b> скачайте BBL/BFL, откройте его в <a href="https://blackbox.betaflight.com/">Betaflight Blackbox Explorer</a>, изучите вкладки Setup, Gyro / PID / Motors и при необходимости экспортируйте CSV. Запись — прошлый полёт: изменение настроек в Configurator не пересчитывает её и не моделирует новый полёт.</div>
<section class=card><h2>План учебного разбора</h2><ol><li>Зафиксируйте источник и имя записи; в Explorer проверьте версию Betaflight, длительность, частоту, интервалы времени и предупреждения декодера.</li><li>Составьте перечень реально имеющихся полей. Для спектра gyro проверьте, записаны ли сырой/нефильтрованный и фильтрованный гироскоп; не подменяйте отсутствующие RPM оборотами мотора.</li><li>Выберите непрерывный участок и одну ось; постройте спектр сигнала и отметьте пики. Запишите частоту дискретизации, окно и длину сегмента. Найквист — верхняя граница представимой полосы, но не гарантия отсутствия алиасинга.</li><li>Сопоставьте пики с throttle и, только когда поле eRPM действительно присутствует и валидно, с оборотами. Отделяйте наблюдаемую корреляцию от доказательства причины.</li><li>Сформулируйте гипотезу о фильтре и ограничения вывода. Нельзя задним числом применить новый notch к записанному полёту или доказать эффект настройки на одной записи.</li></ol><p><a class=download href="/docs/blackbox-mentor-guide.md">Открыть последовательную менторскую методичку</a> — 75–100 минут практики: этапы, вопросы наставника, задания по двум записям, образец отчёта и критерии готовности.</p><p class=source>Для корректного сравнения «до/после» нужны проверяемые записи обоих состояний и сопоставимые режимы полёта, аппаратура и участки. Из-за отличий между полётами это не автоматически контролируемый эксперимент.</p></section>
{''.join(cards)}
<section class=card><h2>Происхождение и права</h2><p>Каталог фиксирует ссылки на конкретные GitHub blobs и проверяет Git SHA-1 при загрузке. Репозитории: <a href="https://github.com/pichim/bf_controller_tuning">pichim/bf_controller_tuning</a> (GPL-3.0 для проекта) и <a href="https://github.com/aprskalo1/betaflight-blackbox-analyzer">aprskalo1/betaflight-blackbox-analyzer</a> (явная лицензия репозитория не указана). Лицензия исходного кода сама по себе не устанавливает права на пользовательские журналы полётов. Каталог предназначен для личного учебного доступа: перед публичной перепубликацией записей запросите разрешение правообладателя.</p></section></main></html>'''.replace("__NAV_STYLE__", nav_style).replace("__NAV__", nav)
