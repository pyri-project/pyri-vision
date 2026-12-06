// An image view drawn with PixiJS (WebGL): shows camera frames scaled to fit its container.
//
//     const view = await PyriImageView.create(container);
//     await view.showImage(jpegBytes);   // Uint8Array of a JPEG or PNG; resolves when the frame is shown
//     view.destroy();
//
// The frame is decoded by the browser off the main thread (createImageBitmap) and uploaded to the GPU as a texture,
// so there is no base64 string and no <img> to decode. The container is resized by the WebUI's layout, so the view
// follows it with a ResizeObserver. container.pyriImageView is the view (the tests use it).

(function () {
    "use strict";

    function mimeType(bytes) {
        if (bytes.length >= 4 && bytes[0] === 0x89 && bytes[1] === 0x50 && bytes[2] === 0x4e && bytes[3] === 0x47) {
            return "image/png";
        }
        return "image/jpeg";
    }

    class PyriImageView {
        static async create(container) {
            const view = new PyriImageView(container);
            await view._init();
            return view;
        }

        constructor(container) {
            this.container = container;
            // The number of frames shown, and the size of the last one
            this.frames = 0;
            this.imageWidth = 0;
            this.imageHeight = 0;
            this.destroyed = false;
            this._bitmap = null;
        }

        async _init() {
            this.app = new PIXI.Application();
            await this.app.init({
                width: Math.max(1, this.container.clientWidth),
                height: Math.max(1, this.container.clientHeight),
                backgroundAlpha: 0,
                antialias: false,
                autoDensity: true,
                resolution: window.devicePixelRatio || 1,
            });
            const canvas = this.app.canvas;
            canvas.style.position = "absolute";
            canvas.style.left = "0";
            canvas.style.top = "0";
            this.container.appendChild(canvas);
            this.sprite = new PIXI.Sprite();
            this.app.stage.addChild(this.sprite);
            this._resizeObserver = new ResizeObserver(() => this._resize());
            this._resizeObserver.observe(this.container);
            this.container.pyriImageView = this;
        }

        _resize() {
            if (this.destroyed) return;
            const w = Math.max(1, this.container.clientWidth);
            const h = Math.max(1, this.container.clientHeight);
            this.app.renderer.resize(w, h);
            this._fit();
        }

        _fit() {
            if (!this.imageWidth || !this.imageHeight) return;
            const screen = this.app.screen;
            const scale = Math.min(screen.width / this.imageWidth, screen.height / this.imageHeight);
            this.sprite.scale.set(scale);
            this.sprite.position.set((screen.width - this.imageWidth * scale) / 2,
                                     (screen.height - this.imageHeight * scale) / 2);
        }

        // bytes: Uint8Array of a JPEG or PNG. Resolves when the frame is shown.
        async showImage(bytes) {
            const bitmap = await createImageBitmap(new Blob([bytes], { type: mimeType(bytes) }));
            if (this.destroyed) {
                bitmap.close();
                return;
            }
            const oldTexture = this.sprite.texture;
            const oldBitmap = this._bitmap;
            this.sprite.texture = PIXI.Texture.from(bitmap);
            this._bitmap = bitmap;
            this.imageWidth = bitmap.width;
            this.imageHeight = bitmap.height;
            this._fit();
            // Free the previous frame's GPU texture and decoded image
            if (oldTexture && oldTexture !== PIXI.Texture.EMPTY) oldTexture.destroy(true);
            if (oldBitmap) oldBitmap.close();
            this.frames++;
        }

        destroy() {
            if (this.destroyed) return;
            this.destroyed = true;
            this._resizeObserver?.disconnect();
            this.app.destroy({ removeView: true }, { children: true, texture: true, textureSource: true });
            if (this._bitmap) this._bitmap.close();
            this._bitmap = null;
            delete this.container.pyriImageView;
        }
    }

    window.PyriImageView = PyriImageView;
})();
