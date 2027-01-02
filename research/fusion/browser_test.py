from pathlib import Path
from playwright.sync_api import sync_playwright
def run():
    root=Path('fusion').resolve()
    with sync_playwright()as pp:
        browser=pp.chromium.launch(channel='msedge',headless=True)
        page=browser.new_page(viewport={'width':1360,'height':900})
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.goto((root/'replay.html').as_uri())
        page.wait_for_selector('#events .item',timeout=8000)
        for i in range(page.locator('#scene option').count()):
            page.select_option('#scene',index=i)
            page.wait_for_function('scene && scene.c[0]===bank.items[document.querySelector("#scene").selectedIndex].c[0]')
            assert page.locator('#events .item').count()==3
            page.locator('#push').click()
        print('replay',page.locator('#scene option').count(),errors)
        if (root/'dashboard.html').exists():
            page.goto((root/'dashboard.html').as_uri())
            for width in [1360,390]:
                page.set_viewport_size({'width':width,'height':880})
                for i in range(page.locator('nav button').count()):
                    page.locator('nav button').nth(i).click()
                    assert page.locator('tbody tr').count()>=3
                    assert page.evaluate('document.documentElement.scrollWidth<=window.innerWidth')
            print('dashboard',errors)
        assert not errors
        browser.close()
if __name__=='__main__':run()
