// Необязательная настоящая браузерная проверка; запускается через pytest при заданных BFEMU_BROWSER_*.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const puppeteer = require(process.env.BFEMU_BROWSER_MODULE);

(async () => {
  const browser = await puppeteer.launch({executablePath: process.env.BFEMU_BROWSER_EXECUTABLE,
    headless: true, args: ['--no-sandbox', '--disable-dev-shm-usage']});
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    const realReport = fs.readFileSync(process.argv[3], 'utf8');
    let response = realReport, blocked = 0;
    await page.setRequestInterception(true);
    page.on('request', req => {
      if (req.url().includes('evil.invalid')) { blocked++; return req.abort(); }
      if (req.url().includes('/api/aircraft-sitl/prepare')) return req.respond({status:200, contentType:'application/json',body:'{"state":"ready"}'});
      if (req.url().includes('/api/pid-trainer/lockstep')) return req.respond({status:200,contentType:'application/json',body:response});
      req.continue();
    });
    await page.goto(process.argv[2]+'/pid-trainer', {waitUntil:'networkidle2'});
    await page.waitForFunction(() => document.querySelector('#profile').textContent.includes('Активный профиль'));
    await page.click('#pair-run');
    await page.waitForFunction(() => document.querySelector('#pair-status').textContent.includes('Повторы в заданном допуске'), {timeout:30000});
    const visible = await page.$eval('#pair-report', el => ({tag:el.tagName, hidden:el.hidden,
      text:el.innerText, charts:el.querySelectorAll('svg').length, curves:el.querySelectorAll('polyline').length,
      box:el.querySelector('svg')?.getAttribute('viewBox'), width:el.querySelector('svg')?.getBoundingClientRect().width,
      peakLines:el.querySelectorAll('line.peak-marker').length,eventLines:el.querySelectorAll('line.event-marker').length,
      stroked:el.querySelectorAll('polyline[stroke][points]').length,
      links:el.querySelectorAll('iframe').length}));
    assert.equal(visible.tag,'DIV'); assert.equal(visible.hidden,false);
    assert(visible.text.includes('Повторяемость в заданном допуске')); assert.equal(visible.charts,5);
    assert.equal(visible.curves,12); assert.equal(visible.stroked,12); assert.equal(visible.peakLines,10);
    assert.equal(visible.eventLines,process.argv[4] === 'gust' ? 5 : 0); assert.equal(visible.box,'0 0 1000 250'); assert(visible.width > 100); assert.equal(visible.links,0);
    assert(await page.$eval('#pair-technical-report', el => el.textContent.includes('32 отсчёта PID')));
    assert.equal(await page.$eval('#pair-download', el => el.hidden), false);

    const sanitized = await page.evaluate(() => {
      window.injected = false;
      const el=document.createElement('div');
      showPairReport(el, '<!doctype html><html><body><h1 onclick="window.injected=true">Безопасно</h1><script>window.injected=true</script><img src="http://evil.invalid/a" onerror="window.injected=true"><a href="javascript:alert(1)">опасно</a><svg viewBox="0 0 100 100"><foreignObject><div>опасно</div></foreignObject><path d="M0 0H5" fill="url(http://evil.invalid/b)" onload="window.injected=true"/><line x1="1" y1="2" x2="3" y2="4" stroke="#fff"/></svg></body></html>', true);
      document.body.append(el);
      return {html:el.innerHTML, dangerous:el.querySelectorAll('script,img,iframe,a,foreignObject').length,
        onclick:el.querySelector('h1').hasAttribute('onclick'),fill:el.querySelector('path').getAttribute('fill'), injected:window.injected};
    });
    assert.equal(sanitized.dangerous,0); assert.equal(sanitized.onclick,false);
    assert.equal(sanitized.fill,null); assert.equal(sanitized.injected,false); assert.equal(blocked,0);

    response = JSON.stringify({status:'not_reproducible',html:'<!doctype html><html><body><h1>Данные не воспроизводятся</h1></body></html>',technical_html:'<p>Причина</p>'});
    await page.click('#pair-run');
    await page.waitForFunction(() => document.querySelector('#pair-status').textContent.includes('не воспроизводится'));
    assert((await page.$eval('#pair-report', el=>el.innerText)).includes('Данные не воспроизводятся'));
    response = JSON.stringify({status:'reproducible',html:'<!doctype html><html><body><p>Нет заголовка</p></body></html>',technical_html:'<p>Причина</p>'});
    await page.click('#pair-run');
    await page.waitForFunction(() => document.querySelector('#pair-status').textContent.includes('Скачайте отчёт'));
    assert.equal(await page.$eval('#pair-download', el=>el.hidden),false);
    assert.equal(await page.$eval('#pair-report', el=>el.hidden),true);
    assert.deepEqual(errors,[]);
    console.log('Большой отчёт, графики, изоляция HTML, невоспроизводимость и резервное скачивание проверены.');
  } finally { await browser.close(); }
})().catch(e=>{console.error(e);process.exit(1)});
