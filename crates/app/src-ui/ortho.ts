// SPDX-License-Identifier: AGPL-3.0-or-later

// Short, visible warning over the 3D viewer when the aerial photo could not be fetched: which
// provider failed, with what status and after how many attempts, plus a button to try again.
// The server page that caused it is never shown.
//
// «Reintentar» no rehace la escena: pide al servidor solo las teselas que faltan o que van en
// baja calidad y cambia el mapa del material del terreno en el visor. Solo cuando la vista previa
// no tiene ninguna foto que repintar se regenera entera.

import { apiFetch } from "./api";
import { elevationFellBack, elevationNoticeMessage } from "./elevation";
import { t } from "./i18n";
import { appendLog, el, state } from "./state";
import type { ElevationSummary, OrthoFailure, OrthoSummary } from "./types";

let retryAction: (() => void) | null = null;
let lastOrtho: OrthoSummary | null = null;

function failureHead(failure: OrthoFailure): string {
  switch (failure.kind) {
    case "http":
      return failure.status
        ? t("ortho.detail.http", { provider: failure.provider, status: failure.status })
        : t("ortho.detail.http.none", { provider: failure.provider });
    case "timeout":
      return t("ortho.detail.timeout", { provider: failure.provider });
    case "network":
      return t("ortho.detail.network", { provider: failure.provider });
    case "not_image":
      return t("ortho.detail.not_image", { provider: failure.provider });
    default:
      return failure.provider;
  }
}

/** "IGN: error 502 tras 3 intentos" — never the HTML body the WMS sent. */
export function orthoFailureDetail(failure: OrthoFailure): string {
  const head = failureHead(failure);
  const tail =
    failure.attempts <= 1
      ? t("ortho.attempts.one")
      : t("ortho.attempts.many", { attempts: failure.attempts });
  return `${head} ${tail}`;
}

/** Lo que el aviso tiene que decir de la foto de la última generación (vacío: nada que decir). */
export function orthoNoticeMessage(ortho: OrthoSummary | null | undefined): string {
  if (!ortho) return "";
  if (!ortho.available && ortho.failure) {
    return t("ortho.unavailable", { detail: orthoFailureDetail(ortho.failure) });
  }
  const parts: string[] = [];
  if (ortho.tiles_failed > 0) {
    parts.push(t("ortho.partial", { failed: ortho.tiles_failed, total: ortho.tiles_total }));
  }
  if ((ortho.tiles_low_quality ?? 0) > 0) {
    parts.push(
      t("ortho.lowQuality", {
        low: ortho.tiles_low_quality ?? 0,
        total: ortho.tiles_total,
      })
    );
  }
  return parts.join(" ");
}

/**
 * «Reintentar» pide solo teselas cuando la escena ya tiene foto que repintar; si no hay ninguna
 * (la vista previa se generó sin foto), hay que regenerarla para que aparezca.
 */
export function orthoRetryMode(ortho: OrthoSummary | null | undefined): "tiles" | "regenerate" {
  return ortho?.available ? "tiles" : "regenerate";
}

export function hideOrthoNotice(): void {
  el("ortho-notice")?.classList.add("hidden");
}

/**
 * Shows the warning that matches the last build: the aerial photo and, when the relief had to
 * come from a fallback provider, that too. The same banner carries both, so they never overlap.
 */
export function showOrthoNotice(
  ortho: OrthoSummary | null | undefined,
  elevation: ElevationSummary | null | undefined = null
): void {
  const box = el("ortho-notice");
  const text = el("ortho-notice-text");
  const retry = el<HTMLButtonElement>("btn-ortho-retry");
  if (!box || !text) return;

  lastOrtho = ortho ?? null;
  const message = [orthoNoticeMessage(ortho), elevationNoticeMessage(elevation)]
    .filter((part) => part !== "")
    .join(" ");
  if (!message) {
    hideOrthoNotice();
    return;
  }

  text.textContent = message;
  if (retry) {
    // «Reintentar» only re-asks the aerial photo, so it is offered only when the photo has news.
    retry.hidden = orthoNoticeMessage(ortho) === "";
    retry.textContent = t("ortho.retry");
  }
  box.classList.remove("hidden");
  box.classList.toggle("warn", !ortho?.available || elevationFellBack(elevation));
}

interface OrthoRetryReply {
  id: number;
  textures: string[];
  version: number;
  tiles_total: number;
  tiles_failed: number;
  tiles_low_quality: number;
  recovered: number;
}

function textureUrl(reply: OrthoRetryReply, texture: string): string {
  return `/api/preview/texture?id=${reply.id}&name=${encodeURIComponent(texture)}&v=${reply.version}`;
}

/** Pide al servidor las teselas que faltan de esta escena, sin regenerarla. */
async function requestMissingTiles(sceneId: number): Promise<OrthoRetryReply> {
  const res = await apiFetch("/api/preview/ortho/retry", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ id: sceneId }),
  });
  const data = (await res.json()) as OrthoRetryReply & { error?: string };
  if (!res.ok || data.error) {
    throw new Error(data.error || `HTTP ${res.status}`);
  }
  return data;
}

export function initOrthoNotice(options: {
  /** Vuelve a generar la vista previa entera (solo cuando no hay foto que repintar). */
  regenerate: () => void;
  /** Cambia el mapa de una loseta del terreno por la textura recién recompuesta. */
  replaceTexture: (url: string, textureName: string) => boolean;
}): void {
  retryAction = () => {
    const ortho = lastOrtho;
    const sceneId = state.lastPreview?.scene_id ?? 0;
    if (orthoRetryMode(ortho) === "regenerate" || !sceneId) {
      options.regenerate();
      return;
    }
    void (async () => {
      appendLog(t("ortho.retry.asking"));
      try {
        const reply = await requestMissingTiles(sceneId);
        if (reply.recovered > 0) {
          let swapped = 0;
          for (const texture of reply.textures) {
            if (options.replaceTexture(textureUrl(reply, texture), texture)) swapped += 1;
          }
          appendLog(
            t(swapped > 0 ? "ortho.retry.recovered" : "ortho.retry.noMaterial", {
              recovered: reply.recovered,
            })
          );
        } else {
          appendLog(t("ortho.retry.nothing"));
        }
        const updated: OrthoSummary = {
          ...(ortho as OrthoSummary),
          tiles_total: reply.tiles_total,
          tiles_failed: reply.tiles_failed,
          tiles_low_quality: reply.tiles_low_quality,
        };
        if (state.lastBuildSummary?.ortho) {
          state.lastBuildSummary.ortho = updated;
        }
        showOrthoNotice(updated);
      } catch (error) {
        appendLog(t("ortho.retry.failed", { message: (error as Error).message }));
        options.regenerate();
      }
    })();
  };
  const close = el<HTMLButtonElement>("btn-ortho-close");
  if (close) {
    close.title = t("ortho.close");
    close.setAttribute("aria-label", t("ortho.close"));
    close.addEventListener("click", () => hideOrthoNotice());
  }
  el("btn-ortho-retry")?.addEventListener("click", () => {
    hideOrthoNotice();
    retryAction?.();
  });
}
