/** Everything that names the paper, its authors, or a link lives here. */

export const project = {
  name: 'Trochoids',
  title: 'Linear Switching Inequalities for Time-Optimal Dubins Path Planning in Steady Wind',
  /** One sentence for search results and link previews. */
  description:
    'A solver for time-optimal Dubins paths in steady wind. It rules out trajectory types before solving them, and its arrival times are the same as when all six types are solved.',
  /** Shown in orange under the title; undefined hides the line. */
  venue: undefined as string | undefined,
};

export interface Author {
  name: string;
  url: string;
  /** 1-based indices into `affiliations`. */
  affiliations: number[];
}

/** In paper order. */
export const authors: Author[] = [
  { name: 'Oswaldo Ramirez', url: 'https://oramirez2025.github.io/', affiliations: [1] },
  { name: 'Jaron Miller', url: 'https://github.com/jaronmiller5', affiliations: [2] },
  { name: 'Sebastian Scherer', url: 'https://www.ri.cmu.edu/directory/sebastian-scherer', affiliations: [1] },
  { name: 'Brady Moon', url: 'https://bradymoon.com', affiliations: [2] },
];

export const affiliations = ['Carnegie Mellon University', 'Brigham Young University'];

/**
 * The preprint's arXiv ID, e.g. '2601.01234'. Until it is set, the Paper and
 * arXiv buttons show "soon" and the BibTeX entry has no arXiv fields.
 */
export const arxivId = undefined as string | undefined;

/** The YouTube video ID (the part after `youtu.be/`), embedded under the hero and behind the Video button. */
export const youtubeId = '-8vZQPLiLB8';

/** The year in the BibTeX entry. */
export const year = 2026;

export const repoUrl = 'https://github.com/BYU-FROST-Lab/trochoids';

/** The hero buttons. A button without a link shows as "soon". */
export const links = {
  paper: arxivId && `https://arxiv.org/pdf/${arxivId}`,
  arxiv: arxivId && `https://arxiv.org/abs/${arxivId}`,
  code: repoUrl,
  video: `https://youtu.be/${youtubeId}`,
};

export const lab = {
  name: 'FROST Lab',
  url: 'https://frostlab.byu.edu',
};
