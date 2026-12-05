#pragma once

#include "Video.h"

typedef struct _RTPV_QUEUE_ENTRY {
    struct _RTPV_QUEUE_ENTRY* next;
    struct _RTPV_QUEUE_ENTRY* prev;
    PRTP_PACKET packet;
    uint64_t receiveTimeUs;
    uint64_t presentationTimeUs;
    uint32_t rtpTimestamp;
    int length;
    bool isParity;
} RTPV_QUEUE_ENTRY, *PRTPV_QUEUE_ENTRY;

typedef struct _RTPV_QUEUE_LIST {
    PRTPV_QUEUE_ENTRY head;
    PRTPV_QUEUE_ENTRY tail;
    uint32_t count;
} RTPV_QUEUE_LIST, *PRTPV_QUEUE_LIST;

typedef struct _RTP_VIDEO_QUEUE {
    RTPV_QUEUE_LIST pendingFecBlockList;
    RTPV_QUEUE_LIST completedFecBlockList;

    uint64_t bufferFirstRecvTimeUs;
    uint32_t bufferLowestSequenceNumber;
    uint32_t bufferHighestSequenceNumber;
    uint32_t bufferFirstParitySequenceNumber;
    uint32_t bufferDataPackets;
    uint32_t bufferParityPackets;
    uint32_t receivedDataPackets;
    uint32_t receivedParityPackets;
    uint32_t receivedHighestSequenceNumber;
    uint32_t fecPercentage;
    uint32_t nextContiguousSequenceNumber;
    uint32_t missingPackets; // # of holes behind receivedHighestSequenceNumber
    bool useFastQueuePath;
    bool reportedLostFrame;

    uint32_t currentFrameNumber;

    bool multiFecCapable;
    uint8_t multiFecCurrentBlockNumber;
    uint8_t multiFecLastBlockNumber;

    uint64_t lastOosFramePresentationTimestamp;
    bool receivedOosData;

    // When the current frame is cut short if it hasn't completed (see
    // LiSetPartialFrameDeadline()), and how much of it must have arrived by then. How much
    // longer a frame nearly complete then may take (see LiSetPartialFrameGrace()), and
    // whether it has had that time added to its deadline.
    bool partialDeadlineActive;
    uint64_t partialDeadlineUs;
    int partialMinPercent;
    int partialGraceUs;
    int partialGraceMinPercent;
    bool partialGraced;

    // The frame last cut short at its deadline, while the rest of it arrives and is
    // discarded: how many packets of each FEC block are in, how many each needs (0 until
    // one of its packets says), and when the whole frame would have been complete, 0 until
    // then. Reported to the depacketizer once a later frame starts (see
    // reportCutFrameTail()).
    bool cutTailActive;
    uint32_t cutTailFrameNumber;
    uint64_t cutTailPresentationTimeUs;
    uint8_t cutTailLastBlock;
    uint16_t cutTailReceived[4];
    uint16_t cutTailNeeded[4];
    uint64_t cutTailCompleteUs;

    RTP_VIDEO_STATS stats; // the above values are short-lived, this tracks stats for the life of the queue
} RTP_VIDEO_QUEUE, *PRTP_VIDEO_QUEUE;

#define RTPF_RET_QUEUED    0
#define RTPF_RET_REJECTED  1

void RtpvInitializeQueue(PRTP_VIDEO_QUEUE queue);
void RtpvCleanupQueue(PRTP_VIDEO_QUEUE queue);
int RtpvAddPacket(PRTP_VIDEO_QUEUE queue, PRTP_PACKET packet, int length, PRTPV_QUEUE_ENTRY packetEntry);
uint32_t RtpvGetCurrentFrameNumber(PRTP_VIDEO_QUEUE queue);
bool RtpvGetPartialFrameDeadline(PRTP_VIDEO_QUEUE queue, uint64_t* deadlineUs);
void RtpvCheckPartialFrameDeadline(PRTP_VIDEO_QUEUE queue, uint64_t nowUs);
void RtpvSubmitQueuedPackets(PRTP_VIDEO_QUEUE queue);
