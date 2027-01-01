// SPDX-License-Identifier: AGPL-3.0-or-later

// Suggested name of the card. The name in Content Manager is the one the user writes, so a
// suggestion only fills an empty field unless the user asks for it with the button.

/**
 * Value to write into the name field, or `null` when the field must stay as it is.
 *
 * `forced` is the button the user pressed; without it the suggestion only fills a field that is
 * still empty, so a name already written is never overwritten behind the user's back.
 */
export function suggestionForField(
  typed: string,
  suggestion: string | null,
  forced: boolean
): string | null {
  const clean = (suggestion ?? "").trim();
  if (!clean) return null;
  if (!forced && typed.trim().length > 0) return null;
  return clean;
}

/**
 * Folder name of the track, built from the card name: whatever the user types ends up as an
 * installed folder, and Content Manager shows that folder too.
 */
export function cardSlug(name: string, fallback: string): string {
  const slug = name
    .normalize("NFD")
    .replace(/[\u0300-\u036f]/g, "")
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "_")
    .replace(/^_+|_+$/g, "");
  return slug || fallback;
}
