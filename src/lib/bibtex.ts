import { arxivId, authors, year } from '../config';

// Written out by hand, as in the code's README: the braces keep BibTeX styles
// from lowercasing "Dubins", and the line break keeps the entry narrow.
const title = `Linear Switching Inequalities for Time-Optimal {Dubins} Path Planning
            in Steady Wind`;

// "Oswaldo Ramirez" becomes "Ramirez, Oswaldo".
const authorList = authors
  .map(({ name }) => {
    const names = name.split(' ');
    return `${names.at(-1)}, ${names.slice(0, -1).join(' ')}`;
  })
  .join(' and ');

/** The page's citation, with the arXiv fields once `arxivId` is set in config.ts. */
export function bibtex(): string {
  const fields = [`title  = {${title}}`, `author = {${authorList}}`, `year   = {${year}}`];
  if (arxivId) {
    fields.push(
      `eprint = {${arxivId}}`,
      `archivePrefix = {arXiv}`,
      `primaryClass  = {cs.RO}`,
      `url    = {https://arxiv.org/abs/${arxivId}}`,
    );
  }
  return `@misc{ramirez${year}linear,\n  ${fields.join(',\n  ')}\n}`;
}
