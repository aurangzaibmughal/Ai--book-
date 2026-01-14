/**
 * ChatInput component - Text input with send button
 *
 * Displays text input, send button, loading indicator, and character count.
 * Shows selected text preview when text is selected.
 */

import React, { useState, useRef, useEffect } from 'react';
import './ChatInput.css';

interface ChatInputProps {
  onSend: (message: string) => void;
  isLoading: boolean;
  selectedText: string | null;
  onClearSelection: () => void;
}

export const ChatInput: React.FC<ChatInputProps> = ({
  onSend,
  isLoading,
  selectedText,
  onClearSelection
}) => {
  const [message, setMessage] = useState('');
  const textareaRef = useRef<HTMLTextAreaElement>(null);
  const maxLength = 1000;

  // Auto-resize textarea
  useEffect(() => {
    if (textareaRef.current) {
      textareaRef.current.style.height = 'auto';
      textareaRef.current.style.height = `${textareaRef.current.scrollHeight}px`;
    }
  }, [message]);

  const handleSend = () => {
    if (message.trim() && !isLoading) {
      onSend(message.trim());
      setMessage('');
    }
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLTextAreaElement>) => {
    if (e.key === 'Enter' && !e.shiftKey) {
      e.preventDefault();
      handleSend();
    }
  };

  const characterCount = message.length;
  const isNearLimit = characterCount > maxLength * 0.8;
  const isOverLimit = characterCount > maxLength;

  return (
    <div className="chat-input-container">
      {selectedText && (
        <div className="selected-text-preview">
          <div className="selected-text-header">
            <span className="selected-text-label">📝 Selected Text</span>
            <button
              className="clear-selection-btn"
              onClick={onClearSelection}
              title="Clear selection"
            >
              <svg width="16" height="16" viewBox="0 0 16 16" fill="currentColor">
                <path d="M4.646 4.646a.5.5 0 0 1 .708 0L8 7.293l2.646-2.647a.5.5 0 0 1 .708.708L8.707 8l2.647 2.646a.5.5 0 0 1-.708.708L8 8.707l-2.646 2.647a.5.5 0 0 1-.708-.708L7.293 8 4.646 5.354a.5.5 0 0 1 0-.708z"/>
              </svg>
            </button>
          </div>
          <div className="selected-text-content">
            {selectedText}
          </div>
        </div>
      )}

      <div className="input-wrapper">
        <textarea
          ref={textareaRef}
          className="chat-input"
          value={message}
          onChange={(e) => setMessage(e.target.value)}
          onKeyDown={handleKeyDown}
          placeholder={
            selectedText
              ? "Ask a question about the selected text..."
              : "Ask a question about the textbook..."
          }
          disabled={isLoading}
          maxLength={maxLength}
          rows={1}
        />
        <button
          className="send-button"
          onClick={handleSend}
          disabled={!message.trim() || isLoading || isOverLimit}
        >
          {isLoading ? (
            <>
              <span className="loading-spinner">⏳</span>
              Sending...
            </>
          ) : (
            <>
              <span>Send</span>
              <svg width="16" height="16" viewBox="0 0 16 16" fill="currentColor">
                <path d="M15.854.146a.5.5 0 0 1 .11.54l-5.819 14.547a.75.75 0 0 1-1.329.124l-3.178-4.995L.643 7.184a.75.75 0 0 1 .124-1.33L15.314.037a.5.5 0 0 1 .54.11ZM6.636 10.07l2.761 4.338L14.13 2.576 6.636 10.07Zm6.787-8.201L1.591 6.602l4.339 2.76 7.494-7.493Z"/>
              </svg>
            </>
          )}
        </button>
      </div>

      {characterCount > 0 && (
        <div
          className={`character-count ${
            isOverLimit ? 'error' : isNearLimit ? 'warning' : ''
          }`}
        >
          {characterCount} / {maxLength}
        </div>
      )}
    </div>
  );
};
