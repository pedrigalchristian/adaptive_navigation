"""Compute RSSI statistics from a recorded CSV (from ``live_read_to_csv``).

Prints the maximum, minimum, precision (smallest non-zero change), average
time between RSSI changes, and the implied update frequency.

Usage::

    python3 scripts/offline_statistics.py -f tests/<run>/output.csv
"""
import pandas as pd
from typing import Union, LiteralString, List, Tuple
import numpy as np
import argparse

# Typing
FileName = LiteralString

# Boolean
VERBOSE = False
DEBUG = True


def parse_args():
	"""Parse ``-f/--file``, the CSV to analyze."""
	parser = argparse.ArgumentParser()

    # Add file
	parser.add_argument("--file", "-f",
                      default='tests/power_level_0_height_0.010/output.csv',
                      type=str, 
                      required=False, 
                      help="File path")
    

	return parser.parse_args()


class PandaDataFrameExtended:
    """A DataFrame wrapper that exposes each column as an attribute.

    Args:
        data: A DataFrame, or a path to a CSV file.
    """

    def __init__(
                self, 
                    data: Union[pd.DataFrame, FileName], 
                    ) -> None:
        

        # Create Panda Frame
        self.data = self.create_panda_dataframe(data)

        # Start and End indices
        self.start: int = 0
        self.end: int = self.data.size

        self.define_col_headers()    

    def define_col_headers(self) -> None:
        """Add one attribute per column (spaces become underscores)."""
        
        # For each column in the data frame
        for c in self.data.columns:

            # Create a class attribute and assign the column
            # NOTE: The .strip() method removes leading and trailing
            # whitespace.
            # NOTE: The .replace(' ', '_') replaces inner spaces with
            # underscores
            self.__setattr__(c.strip().replace(' ', '_'), self.data[c])

        # Prints all the keys
        if VERBOSE: print(self.__dict__.keys())  
        
    @staticmethod
    def create_panda_dataframe(data) -> pd.DataFrame:
        """Return ``data`` as a DataFrame, reading it from CSV if it is a path."""
        
        # Get datatype
        typ = type(data)

        # TODO: Check which type of string
        # TODO: Check if string is invalid
        if typ == str:
            return pd.read_csv(data)
        elif typ == pd.DataFrame:
            return data   

class RSSIData(PandaDataFrameExtended):
    """Statistics over the ``z`` (RSSI) and ``timestamp`` columns."""

    def __init__(
                self, 
                data: Union[pd.DataFrame, FileName], 
                    ) -> None:
        
        # Call PandaDataFrameExtended
        super().__init__(data)

    
        # Extract RSSI data
    
    @property
    def max(self):
        """Strongest RSSI."""
        return np.max(self.z)

    @property
    def min(self):
        """Weakest RSSI."""
        return np.min(self.z)

    @property
    def range(self):
        """Max minus min RSSI."""
        return self.max - self.min
    
    @property
    def precision(self):
        """Smallest non-zero change between successive RSSI samples."""

        min = np.inf

        for i in range(len(self.z) - 1):
            
            if abs(self.z[i + 1] - self.z[i]) < abs(min) and \
                abs(self.z[i + 1] - self.z[i]) > 0:

                min  = self.z[i+1] - self.z[i]

        return min
    
    @property
    def update_freq(self):
        """Average RSSI update rate in Hz."""
        return 1/self.averarge_update_duration

    @property
    def averarge_update_duration(self):
        """Average time between RSSI changes, in seconds.

        Assumes the RSSI only updates when its value changes, so repeated equal
        values make this an overestimate.
        """
        # TODO This is not a good way; this method assumes updates happen
        #      when values are changing, which is not always the case
        
        # Tuple
        last_z_with_associated_timestamp: Tuple[int, float] = (np.nan, self.timestamp[0])

        list_of_diff_timestamps: List[float] = list()

        for i in range(len(self.y)):

            last_z = last_z_with_associated_timestamp[0]
            last_time = last_z_with_associated_timestamp[1]

            if self.z[i] != last_z:
                
                list_of_diff_timestamps.append(
                    self.timestamp[i] - last_time
                )
            
                last_z_with_associated_timestamp = (self.z[i], self.timestamp[i]) 

        # Take average time difference
        # NOTE: Remove the first and last entries using index slicing [1:-1]
        avg_update_duration = np.average(list_of_diff_timestamps[1:-1])

        return avg_update_duration


def example():
    """Load the CSV given on the command line and print its statistics."""

    # Parge arguments
    args = parse_args()  
    print(f"Extracting from {args.file}")
    path = args.file

    # Create class object from CSV file, and
    # Get RSSI peroperties
    data: RSSIData = RSSIData(path)

    # Print properties
    print(f"Max: {data.max}")
    print(f"Min: {data.min}")
    print(f"Precision: {data.precision}")
    print(f"Average update duration {data.averarge_update_duration}")
    print(f"Update Frequency: {data.update_freq}")

def main():
    """Entry point."""
    example()

if __name__ == "__main__":
    main()