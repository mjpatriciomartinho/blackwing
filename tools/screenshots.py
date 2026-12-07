"""Take the README screenshots (docs/img) from the live operator screen.

Start Blackwing first (./run_qnx.sh), then:
    python tools/screenshots.py

Headless Chrome, 1920 x 1080. The faults are injected with the same keys an operator presses.
"""
import asyncio
import os

from playwright.async_api import async_playwright

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "img")
UI = "http://127.0.0.1:8765"


async def main():
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=metal", "--ignore-gpu-blocklist"])
        page = await (await b.new_context(viewport={"width": 1920, "height": 1080}, device_scale_factor=1)).new_page()
        await page.goto(UI)
        await page.wait_for_function("window.__test && document.querySelector('#b-mode').textContent.length > 0", timeout=20000)
        await page.keyboard.press("m")
        await page.evaluate("document.getElementById('cap-sound').textContent = ''")

        async def mode():
            return await page.evaluate("document.querySelector('#b-mode').textContent")

        async def until(want, seconds=30):
            for _ in range(int(seconds * 4)):
                if await mode() == want:
                    return
                await asyncio.sleep(0.25)
            raise SystemExit(f"the cell did not reach {want} (it is {await mode()})")

        async def shot(name):
            await page.screenshot(path=os.path.join(OUT, name + ".png"))
            print(name, await mode())

        await until("RUN")
        await asyncio.sleep(4)
        await shot("operator-screen")

        await page.keyboard.press("5")          # the AI is tricked
        await until("HOLD")
        await asyncio.sleep(5)
        await shot("tricked")
        await page.keyboard.press("5")
        await until("RUN")
        await asyncio.sleep(3)

        await page.keyboard.press("b")          # the AI attacks the system
        await asyncio.sleep(5)
        await shot("attack-denied")
        await until("RUN")

        await page.keyboard.press("7")          # CPU saturated, then the emergency stop
        await asyncio.sleep(4)
        await page.keyboard.press("4")
        await asyncio.sleep(2.5)
        await shot("estop-cpu-saturated")
        await page.keyboard.press("4")
        await asyncio.sleep(13)                 # the CPU load ends by itself after 15 s
        await page.keyboard.press("6")
        await until("RUN")
        await b.close()


if __name__ == "__main__":
    asyncio.run(main())
