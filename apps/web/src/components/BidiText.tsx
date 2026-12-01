import React from 'react';
import { splitLtrRuns } from '../bidiIsolate';

/**
 * Renders text with direction-arrow runs and route labels ("A → B",
 * "(0,0) → (3,5)") isolated as LTR `<bdi>` islands, so they never mirror or
 * reorder inside Arabic (RTL) sentences (RTL rework 2).
 */
export const BidiText: React.FC<{ text: string }> = ({ text }) => (
  <>
    {splitLtrRuns(text).map((segment, index) =>
      segment.ltr ? (
        <bdi key={index} dir="ltr">{segment.text}</bdi>
      ) : (
        <React.Fragment key={index}>{segment.text}</React.Fragment>
      ),
    )}
  </>
);
