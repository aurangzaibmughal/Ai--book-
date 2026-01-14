/**
 * ChatButton component - Floating chat button in bottom-right corner
 *
 * This component displays a floating button that opens the chat window.
 * Shows a badge when text is selected.
 */

import React, { useState, useEffect } from 'react';
import './ChatButton.css';

interface ChatButtonProps {
  onClick: () => void;
  hasSelectedText: boolean;
}

export const ChatButton: React.FC<ChatButtonProps> = ({ onClick, hasSelectedText }) => {
  const [isVisible, setIsVisible] = useState(true);

  useEffect(() => {
    // Hide button when scrolling (optional UX enhancement)
    let scrollTimeout: NodeJS.Timeout;

    const handleScroll = () => {
      setIsVisible(false);
      clearTimeout(scrollTimeout);
      scrollTimeout = setTimeout(() => setIsVisible(true), 150);
    };

    window.addEventListener('scroll', handleScroll);
    return () => {
      window.removeEventListener('scroll', handleScroll);
      clearTimeout(scrollTimeout);
    };
  }, []);

  return (
    <button
      className={`chat-button ${isVisible ? 'visible' : 'hidden'}`}
      onClick={onClick}
      aria-label="Open chat"
      title="Ask questions about the textbook"
    >
      <svg
        width="24"
        height="24"
        viewBox="0 0 24 24"
        fill="none"
        xmlns="http://www.w3.org/2000/svg"
      >
        <path
          d="M20 2H4C2.9 2 2 2.9 2 4V22L6 18H20C21.1 18 22 17.1 22 16V4C22 2.9 21.1 2 20 2Z"
          fill="currentColor"
        />
      </svg>
      {hasSelectedText && (
        <span className="chat-button-badge" title="Text selected">
          1
        </span>
      )}
    </button>
  );
};
