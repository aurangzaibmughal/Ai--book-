/**
 * ChatMessage component - Individual message display
 *
 * Displays user and assistant messages with proper formatting,
 * source citations, and timestamps.
 */

import React from 'react';
import './ChatMessage.css';

interface SourceCitation {
  chunk_id: string;
  chapter_name: string;
  section_title: string;
  page_url: string;
  relevance_score: number;
  excerpt: string;
}

interface ChatMessageProps {
  role: 'user' | 'assistant';
  content: string;
  sources?: SourceCitation[];
  timestamp: string;
  mode?: 'full_book' | 'selected_text';
}

export const ChatMessage: React.FC<ChatMessageProps> = ({
  role,
  content,
  sources,
  timestamp,
  mode
}) => {
  const formatTimestamp = (isoString: string): string => {
    const date = new Date(isoString);
    return date.toLocaleTimeString('en-US', {
      hour: '2-digit',
      minute: '2-digit'
    });
  };

  return (
    <div className={`chat-message ${role}`}>
      <div className="message-header">
        <span className="message-role">
          {role === 'user' ? 'You' : 'AI Assistant'}
        </span>
        <span className="message-timestamp">
          {formatTimestamp(timestamp)}
        </span>
      </div>

      <div className="message-content">
        {content}
      </div>

      {mode && (
        <div className="message-mode">
          <span className="mode-badge">
            {mode === 'full_book' ? '📚 Full Book' : '📝 Selected Text'}
          </span>
        </div>
      )}

      {sources && sources.length > 0 && (
        <div className="message-sources">
          <div className="sources-header">Sources:</div>
          <div className="sources-list">
            {sources.map((source, index) => (
              <a
                key={source.chunk_id}
                href={source.page_url}
                className="source-citation"
                target="_blank"
                rel="noopener noreferrer"
                title={source.excerpt}
              >
                <span className="source-number">{index + 1}</span>
                <div className="source-info">
                  <div className="source-chapter">{source.chapter_name}</div>
                  <div className="source-section">{source.section_title}</div>
                  <div className="source-score">
                    Relevance: {(source.relevance_score * 100).toFixed(0)}%
                  </div>
                </div>
              </a>
            ))}
          </div>
        </div>
      )}
    </div>
  );
};
